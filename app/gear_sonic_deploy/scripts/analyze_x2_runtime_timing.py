#!/usr/bin/env python3
"""Read existing runtime timing CSVs; no ROS/ZMQ, inference or robot commands."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def rows(path):
    with Path(path).open() as handle:
        return list(csv.DictReader(handle))


def number(row, key):
    try:
        value = float(row[key])
        return value if math.isfinite(value) else None
    except (KeyError, ValueError, TypeError):
        return None


def elapsed(row, start, end):
    a, b = number(row, start), number(row, end)
    return b-a if a is not None and b is not None and 0 < a <= b else None


def distribution(values, threshold=.02):
    values = np.array([v for v in values if v is not None and math.isfinite(v) and v >= 0])
    result = dict(count=len(values), median=None, p95=None, p99=None, max=None,
                  above_threshold_count=0, above_threshold_fraction=None, threshold_ms=threshold*1000)
    if len(values):
        count = int(np.count_nonzero(values > threshold))
        result.update(median=float(np.median(values)*1000),
            p95=float(np.percentile(values,95)*1000), p99=float(np.percentile(values,99)*1000),
            max=float(np.max(values)*1000), above_threshold_count=count,
            above_threshold_fraction=count/len(values))
    return result


def summarize(control, writer, planner):
    inference = [r for r in control if number(r,'inference_ok') == 1]
    # A command identity is attached only to a policy command, never safety/hold.
    first = {}
    for row in writer:
        if number(row,'published') != 1 or not number(row,'cycle'):
            continue
        cycle = int(float(row['cycle']))
        if elapsed(row,'ready_s','publish_start_s') is None:
            continue
        if cycle not in first or float(row['publish_start_s']) < float(first[cycle]['publish_start_s']):
            first[cycle] = row
    aligned = []
    for row in inference:
        cycle = int(float(row['cycle']))
        publish = first.get(cycle)
        result = dict(cycle=cycle, entry_s=number(row,'entry_s'), head=number(row,'head'),
            ort_ms=_ms(elapsed(row,'run_start_s','run_end_s')),
            actor_ms=_ms(elapsed(row,'actor_start_s','actor_end_s')),
            callback_ms=_ms(elapsed(row,'entry_s','end_s')),
            snapshot_ms=_ms(elapsed(row,'entry_s','snapshot_end_s')),
            observation_and_fsm_ms=_ms(elapsed(row,'snapshot_end_s','actor_start_s')),
            action_to_ready_ms=_ms(elapsed(row,'actor_end_s','ready_s')),
            ready_to_callback_end_ms=_ms(elapsed(row,'ready_s','end_s')),
            ready_to_first_publish_ms=None, input_to_first_publish_ms=None,
            leg_age_at_run_ms=_ms(elapsed(row,'leg_receipt_s','run_start_s')),
            waist_age_at_run_ms=_ms(elapsed(row,'waist_receipt_s','run_start_s')),
            imu_age_at_run_ms=_ms(elapsed(row,'imu_receipt_s','run_start_s')),
            reference_receipt_age_at_run_ms=_ms(elapsed(row,'reference_receipt_s','run_start_s')),
            publish_start_s=None)
        if publish and number(row,'ready_s') == number(publish,'ready_s'):
            # Join timestamps by identity, not nearest-time interpolation.
            result['publish_start_s'] = number(publish,'publish_start_s')
            result['ready_to_first_publish_ms'] = (float(publish['publish_start_s'])-float(row['ready_s']))*1000
            receipts = [number(row,k) for k in ('leg_receipt_s','waist_receipt_s','arm_receipt_s','head_receipt_s','imu_receipt_s')]
            if all(v is not None and v > 0 for v in receipts):
                age = float(publish['publish_start_s'])-min(receipts)
                if age >= 0: result['input_to_first_publish_ms'] = age*1000
        aligned.append(result)
    groups = {}
    for label, selected in [('all',aligned), ('pose_locomotion',[r for r in aligned if r['head']==0]),
                            ('whole_body',[r for r in aligned if r['head']==1])]:
        stats = {k:distribution([None if r[k] is None else r[k]/1000 for r in selected])
                 for k in aligned[0] if k.endswith('_ms')} if aligned else {}
        groups[label] = dict(inference_cycles=len(selected), measurements_ms=stats)
    # Interval measurements preserve outages. Different states are not joined.
    def gaps(selected, stamp, include=lambda row: True):
        return [float(b[stamp])-float(a[stamp]) for a,b in zip(selected,selected[1:])
                if a.get('state')==b.get('state') and include(a) and include(b)]
    active = [r for r in writer if number(r,'published')==1 and number(r,'cycle') not in (None,0)]
    active_gaps = gaps(writer,'publish_start_s', lambda r: number(r,'published')==1 and number(r,'cycle') not in (None,0))
    published = [r for r in writer if number(r,'published')==1]
    groups['all']['control_entry_interval_ms'] = distribution(gaps(control,'entry_s', lambda r: number(r,'inference_ok')==1))
    groups['all']['writer_policy_publish_interval_ms'] = distribution(active_gaps,.002)
    groups['all']['writer_all_publish_interval_ms'] = distribution(gaps(published,'publish_start_s'),.002)
    groups['all']['writer_callback_interval_ms'] = distribution(gaps(writer,'entry_s'),.002)
    groups['all']['writer_publish_call_ms'] = distribution([elapsed(r,'publish_start_s','publish_end_s') for r in published],.002)
    # Mean interval describes delivered policy commands, NOT nominal timer rate.
    groups['all']['writer_policy_hz_from_mean_interval'] = 1/float(np.mean(active_gaps)) if active_gaps and np.mean(active_gaps)>0 else None
    groups['all']['inference_with_first_publish_match'] = sum(r['publish_start_s'] is not None for r in aligned)
    pstats = {}
    for kind in ('onnx','horizon'):
        calls = [r for r in planner if r.get('kind')==kind]
        good = [r for r in calls if number(r,'ok')==1]
        pstats[kind] = dict(completed=len(good), failures=len(calls)-len(good),
            wall_ms=distribution([elapsed(r,'start_s','end_s') for r in good],16/30),
            failed_wall_ms=distribution([elapsed(r,'start_s','end_s') for r in calls if number(r,'ok')!=1],16/30))
    horizons = [r for r in planner if r.get('kind')=='horizon' and (number(r,'boundary_s') or 0)>0]
    margins = [float(r['boundary_s'])-float(r['end_s']) for r in horizons]
    pstats['horizon_remaining_budget_ms'] = dict(count=len(margins),
        minimum=min(margins)*1000 if margins else None,
        less_than_delivery_20ms=sum(v<.02 for v in margins),
        note='Horizon finished to planned activation; queue/activation checks remain in planner tape.')
    return dict(tracker=groups, planner=pstats, limitations=[
        'Wall timing includes waiting/preemption. It is not CPU kernel time.',
        'ROS publish return is not DDS arrival or motor application; firmware latency is unmeasured.',
        'Reference receipt age describes receiver activity, not age of sampled/generated reference frames.',
        'Snapshots combine latest sources; input age uses callback receipt, not physical sensor acquisition.',
        'No matched first publish can mean ring truncation/no-publish/safety or overwritten command; do not call it a drop without coverage checks.',
        'Control entry spacing is not scheduled wakeup delay. Head0 includes pose-mode standing and gait.',
        'Timing correlation alone does not establish the cause of sim2real gap.']), aligned


def _ms(value):
    return value*1000 if value is not None else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--deploy-log', type=Path, required=True)
    parser.add_argument('--planner-timing', type=Path, nargs='*', default=[])
    parser.add_argument('--start-s', type=float, help='absolute PC2 monotonic seconds')
    parser.add_argument('--end-s', type=float)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.start_s is not None and args.end_s is not None and args.end_s < args.start_s:
        parser.error('--end-s must not precede --start-s')
    def within(r,key):
        t=number(r,key)
        return t is not None and (args.start_s is None or t>=args.start_s) and (args.end_s is None or t<=args.end_s)
    control=[r for r in rows(args.deploy_log/'tracker_timing.csv') if within(r,'entry_s')]
    writer=[r for r in rows(args.deploy_log/'writer_timing.csv') if within(r,'entry_s')]
    planner=[r for p in args.planner_timing for r in rows(p) if within(r,'start_s')]
    result, aligned = summarize(control,writer,planner)
    retention=args.deploy_log/'timing_retention.json'
    result['retention']=json.loads(retention.read_text()) if retention.exists() else None
    result['files']=dict(deploy_log=str(args.deploy_log),planner_timing=[str(p) for p in args.planner_timing])
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    if aligned:
        with (args.output/'timing_aligned.csv').open('w') as f:
            out=csv.DictWriter(f,fieldnames=list(aligned[0])); out.writeheader(); out.writerows(aligned)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        t=np.array([r['entry_s'] for r in aligned]); origin=t[0]
        fig,axes=plt.subplots(3,1,figsize=(13,9),sharex=True)
        for key in ('ort_ms','callback_ms'):
            axes[0].plot(t-origin,[r[key] for r in aligned],label=key)
        axes[0].axhline(20,color='red',ls='--',label='20 ms budget')
        for key in ('ready_to_first_publish_ms','input_to_first_publish_ms','waist_age_at_run_ms'):
            axes[1].plot(t-origin,[r[key] for r in aligned],label=key)
        for kind in ('onnx','horizon'):
            calls=[r for r in planner if r.get('kind')==kind]
            axes[2].scatter([float(r['start_s'])-origin for r in calls],
                [_ms(elapsed(r,'start_s','end_s')) for r in calls],s=12,label=kind)
        for ax in axes:
            ax.set_ylabel('ms'); ax.grid(alpha=.2); ax.legend()
        axes[2].set_xlabel(f'Seconds from PC2 monotonic {origin:.6f}')
        fig.tight_layout(); fig.savefig(args.output/'runtime_timing.png',dpi=150); plt.close(fig)
    print(json.dumps(result['tracker']['all'],indent=2))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
