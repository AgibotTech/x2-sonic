"""Optional stage timing in the process which actually computes G1 plans."""
from contextlib import contextmanager
import os
import time

from sonic_retarget_diagnostics import solver_details
from sonic_planner_scheduling import SchedulingProbe, delta as scheduling_delta


def create_scheduling_probe(level='light'):
    if level not in ('light', 'full', 'off'):
        raise ValueError("Scheduling probe must be 'light', 'full', or 'off'")
    if level == 'off':
        return None, {'probe_level': 'off', 'status': 'not_sampled'}
    try:
        probe = SchedulingProbe() if level == 'light' else SchedulingProbe(level=level)
    except Exception as exc:
        return None, {'probe_level': level,
                      'unavailable': {'probe_init': f'{type(exc).__name__}: {exc}'}}
    try:
        environment = probe.environment()
        environment.setdefault('probe_level', level)
    except Exception as exc:
        environment = {'probe_level': level,
                       'unavailable': {'environment': f'{type(exc).__name__}: {exc}'}}
    return probe, environment


def scheduling_snapshot(probe, level='light'):
    """Even an unexpected diagnostic failure must not replace a plan result."""
    if level == 'off':
        return {'probe_level': 'off', 'status': 'not_sampled', 'probe_wall_seconds': 0.}
    started = time.monotonic()
    try:
        snapshot = probe.snapshot()
        snapshot.setdefault('probe_level', level)
        return snapshot
    except Exception as exc:
        return {'probe_level': level,
                'unavailable': {'snapshot': f'{type(exc).__name__}: {exc}'},
                'probe_wall_seconds': time.monotonic()-started}


def attach_scheduling(record, before, after):
    try:
        if before.get('probe_level') == after.get('probe_level') == 'off':
            record['scheduling'] = {'probe_level': 'off', 'status': 'not_sampled',
                                    'cgroup_status': {'status': 'not_sampled', 'reason': 'probe off'},
                                    'cpu_interpretation': 'not sampled', 'cgroups': [],
                                    'probe_wall_seconds': 0.}
            return
        record['scheduling'] = scheduling_delta(before, after)
    except Exception as exc:
        record['scheduling'] = {'probe_level': after.get('probe_level', 'light')
                                if isinstance(after, dict) else 'unknown',
                                'unavailable': {'delta': f'{type(exc).__name__}: {exc}'}}


class PipelineStageProfiler:
    """Instrument a resident pipeline without creating models or timing warmup.

    A pipeline is owned by one planning thread. Only calls inside ``capture``
    are recorded, so preparation and discarded motion-mode warmups stay out of
    active replan statistics. Process CPU includes all child threads, whereas
    thread CPU excludes ONNX's helpers. Linux probes bracket the timed operation;
    their own overhead is excluded from stage times but included in worker time.
    """

    def __init__(self, pipeline, scheduling_probe='light'):
        self.current = None
        self.probe_level = scheduling_probe
        self.probe, self.environment = create_scheduling_probe(scheduling_probe)
        self.wrap(pipeline.planner, 'horizon', 'g1_onnx_horizon')
        self.wrap(pipeline.planner.engine, 'solve', 'retarget_ik')
        self.wrap(pipeline.processor, 'process', 'reference_constraints')

    @contextmanager
    def capture(self, boundary):
        if self.current is not None:
            raise RuntimeError('Nested G1 stage profiling is unsupported')
        before = scheduling_snapshot(self.probe, self.probe_level)
        started, cpu, process_cpu = time.monotonic(), time.thread_time(), time.process_time()
        record = dict(boundary=float(boundary), started=started, stages=[],
                      outcome='computing', worker_pid=os.getpid())
        self.current = record
        try:
            yield record
            record['outcome'] = 'computed'
        except BaseException as exc:
            record.update(outcome='error', error=f'{type(exc).__name__}: {exc}')
            raise
        finally:
            finished, cpu_finished, process_finished = time.monotonic(), time.thread_time(), time.process_time()
            after = scheduling_snapshot(self.probe, self.probe_level)
            record.update(finished=finished, wall_seconds=finished-started,
                          thread_cpu_seconds=cpu_finished-cpu,
                          process_cpu_seconds=process_finished-process_cpu)
            attach_scheduling(record, before, after)
            record['other_wall_seconds'] = max(0., record['wall_seconds'] - sum(
                stage['wall_seconds'] for stage in record['stages']))
            record['other_thread_cpu_seconds'] = max(0., record['thread_cpu_seconds'] - sum(
                stage['thread_cpu_seconds'] for stage in record['stages']))
            record['other_process_cpu_seconds'] = max(0., record['process_cpu_seconds'] - sum(
                stage['process_cpu_seconds'] for stage in record['stages']))
            record['diagnostic_probe_wall_seconds'] = sum(
                row.get('scheduling', {}).get('probe_wall_seconds', 0.)
                for row in [record, *record['stages']])
            self.current = None

    def wrap(self, owner, name, label):
        operation = getattr(owner, name)

        def measured(*args, **kwargs):
            record = self.current
            if record is None:
                return operation(*args, **kwargs)
            before = scheduling_snapshot(self.probe, self.probe_level)
            started, cpu, process_cpu = time.monotonic(), time.thread_time(), time.process_time()
            result = None
            try:
                result = operation(*args, **kwargs)
                return result
            finally:
                finished, cpu_finished, process_finished = time.monotonic(), time.thread_time(), time.process_time()
                after = scheduling_snapshot(self.probe, self.probe_level)
                stage = dict(stage=label, wall_seconds=finished-started,
                             thread_cpu_seconds=cpu_finished-cpu,
                             process_cpu_seconds=process_finished-process_cpu)
                attach_scheduling(stage, before, after)
                # Reporting must never replace an algorithm result or error.
                try:
                    if label == 'retarget_ik':
                        details = solver_details(result)
                        if details is not None:
                            stage['solver_details'] = details
                    elif (label == 'reference_constraints' and isinstance(result, tuple)
                          and len(result) == 2 and isinstance(result[1], dict)):
                        stage['reference_details'] = {key: result[1][key] for key in (
                            'method', 'frames', 'preview_backend', 'projection_backend', 'preview_iterations',
                            'preview_residual_rad', 'feasibility_correction_max_rad')
                            if key in result[1]}
                except Exception as exc:
                    stage['details_error'] = f'{type(exc).__name__}: {exc}'
                record['stages'].append(stage)

        setattr(owner, name, measured)
