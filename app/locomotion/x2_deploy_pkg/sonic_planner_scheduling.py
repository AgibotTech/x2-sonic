"""Best-effort Linux scheduling counters for read-only Planner diagnostics.

Runqueue counters describe recorded runnable wait, not all off-CPU time. Cgroup
counters belong to each shared group; ancestor values must never be summed.
"""
import math
import os
from pathlib import Path, PurePosixPath
import resource
import threading
import time


def _read(path):
    try:
        return path.read_text().strip()
    except (OSError, UnicodeError):
        return None


def _number(value):
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _cpu_stat(path):
    try:
        rows = (_read(path / 'cpu.stat') or '').splitlines()
        result = {key: int(value) for key, value in (row.split() for row in rows)}
        return result or None
    except (ValueError, TypeError):
        return None


def _unescape(value):
    for code, char in (('040', ' '), ('011', '\t'), ('012', '\n'), ('134', '\\')):
        value = value.replace('\\' + code, char)
    return value


class SchedulingProbe:
    def __init__(self, proc_root='/proc', sys_root='/sys', *, level='light'):
        if level not in ('light', 'full'):
            raise ValueError("Scheduling probe level must be 'light' or 'full'")
        self.level = level
        self.proc, self.sys = Path(proc_root), Path(sys_root)
        self.cgroup_paths = []
        self.cgroup_metadata = self._locate_cgroups()
        # Configuration is collected once; only changing counters belong in
        # the stage brackets. This sysctl is context, not an accounting gate.
        self.sched_schedstats = _number(_read(self.proc / 'sys/kernel/sched_schedstats'))

    def _locate_cgroups(self):
        membership = _read(self.proc / 'self/cgroup')
        mounts = _read(self.proc / 'self/mountinfo')
        if membership is None or mounts is None:
            return {'status': 'unavailable', 'reason': 'cgroup or mountinfo unreadable'}
        unified = [row[3:] for row in membership.splitlines() if row.startswith('0::')]
        if not unified:
            return {'status': 'unsupported', 'reason': 'no cgroup v2 membership; v1 not mapped'}
        current = PurePosixPath(unified[0])
        if not current.is_absolute() or '..' in current.parts:
            return {'status': 'unavailable', 'reason': 'invalid cgroup v2 membership'}
        candidates = []
        for line in mounts.splitlines():
            before, separator, after = line.partition(' - ')
            fields = before.split()
            if not separator or len(fields) < 6 or not after.startswith('cgroup2 '):
                continue
            root, mount = PurePosixPath(_unescape(fields[3])), Path(_unescape(fields[4]))
            if root.is_absolute() and mount.is_absolute() and '..' not in root.parts + mount.parts:
                try:
                    candidates.append((len(root.parts), root, mount, current.relative_to(root)))
                except ValueError:
                    pass
        if not candidates:
            return {'status': 'unavailable', 'reason': 'no matching cgroup v2 mount'}
        _, root, mount, relative = max(candidates, key=lambda row: row[0])
        path = mount.joinpath(*relative.parts)
        while True:
            self.cgroup_paths.append(path)
            if path == mount:
                break
            path = path.parent
        return {'status': 'available', 'membership': str(current),
                'mount_root': str(root), 'mountpoint': str(mount)}

    def snapshot(self):
        started = time.perf_counter()
        tid = threading.get_native_id()
        raw = _read(self.proc / f'self/task/{tid}/schedstat')
        try:
            fields = [int(value) for value in (raw or '').split()]
            stat = dict(zip(('runtime_ns', 'runqueue_wait_ns', 'timeslices'), fields)) \
                if len(fields) == 3 and min(fields) >= 0 else None
        except ValueError:
            stat = None
        try:
            usage = resource.getrusage(resource.RUSAGE_THREAD)
            switches = {'voluntary': usage.ru_nvcsw, 'involuntary': usage.ru_nivcsw}
        except (AttributeError, OSError, ValueError):
            switches = None
        result = {'probe_level': self.level, 'native_thread_id': tid, 'schedstat': stat,
                  'cpu': None, 'sched_schedstats': self.sched_schedstats,
                  'context_switches': switches,
                  'cgroup_status': {'status': 'not_sampled', 'reason': 'light scheduling probe'},
                  'cgroups': []}
        if self.level == 'full':
            # Field 39 is the most recent CPU, not a record of every migration.
            fields = (_read(self.proc / 'thread-self/stat') or '').rpartition(')')[2].split()
            result['cpu'] = _number(fields[36]) if len(fields) > 36 else None
            result['cgroup_status'] = self.cgroup_metadata
            result['cgroups'] = [{'path': str(path), 'scope': 'shared_cgroup',
                                 'cpu_stat': _cpu_stat(path)} for path in self.cgroup_paths]
        result['probe_wall_seconds'] = time.perf_counter() - started
        return result

    def environment(self):
        started = time.perf_counter()
        result = {'probe_level': self.level, 'native_thread_id': threading.get_native_id(),
                  'unavailable': {}}
        try:
            cpus = sorted(os.sched_getaffinity(0))
            result['cpu_affinity'] = cpus
            result['scheduler'] = {'policy': os.sched_getscheduler(0),
                                   'priority': os.sched_getparam(0).sched_priority}
        except (AttributeError, OSError):
            cpus = []
            result['unavailable']['scheduler'] = 'scheduler/affinity unreadable'
        result['cpus'] = []
        for cpu in cpus:
            base = self.sys / f'devices/system/cpu/cpu{cpu}'
            result['cpus'].append({'cpu': cpu,
                'package_id': _number(_read(base / 'topology/physical_package_id')),
                'core_id': _number(_read(base / 'topology/core_id')),
                'thread_siblings_list': _read(base / 'topology/thread_siblings_list'),
                'capacity': _number(_read(base / 'cpu_capacity')),
                'cpuinfo_max_freq_khz': _number(_read(base / 'cpufreq/cpuinfo_max_freq')),
                'scaling_cur_freq_khz': _number(_read(base / 'cpufreq/scaling_cur_freq')),
                'governor': _read(base / 'cpufreq/scaling_governor')})
        result['cgroup_v2'] = dict(self.cgroup_metadata)
        result['cgroup_v2']['ancestors'] = [{'path': str(path), 'scope': 'shared_cgroup',
            'cpu_max': _read(path / 'cpu.max'), 'cpu_stat': _cpu_stat(path)}
            for path in self.cgroup_paths]
        result['sched_schedstats'] = self.sched_schedstats
        result['missing_value_meaning'] = 'unavailable; never equivalent to zero'
        result['probe_wall_seconds'] = time.perf_counter() - started
        return result


def delta(start, end):
    """Counter differences; unknown/reset counters remain None with a reason."""
    unavailable = {}
    for label, row in (('before', start), ('after', end)):
        for key, value in row.get('unavailable', {}).items():
            unavailable[f'{label}:{key}'] = value
    # Records from before probe modes existed contain full snapshots.
    level = end.get('probe_level', start.get('probe_level', 'full'))

    def difference(a, b, key, label, scale=1):
        before, after = (a or {}).get(key), (b or {}).get(key)
        if not isinstance(before, (int, float)) or not isinstance(after, (int, float)):
            unavailable[label] = 'counter unavailable'
        elif after < before:
            unavailable[label] = 'counter reset'
        else:
            return (after - before) / scale if scale != 1 else after - before
        return None

    same_thread = start.get('native_thread_id') == end.get('native_thread_id')
    a, b = (start.get('schedstat'), end.get('schedstat')) if same_thread else (None, None)
    reset = bool(a and b and any(b[key] < a[key] for key in a))
    result = {'probe_level': level,
              'runtime_seconds': difference(a, b, 'runtime_ns', 'runtime_seconds', 1e9),
              'timeslices': difference(a, b, 'timeslices', 'timeslices'),
              'runqueue_wait_seconds': difference(a, b, 'runqueue_wait_ns',
                                                  'runqueue_wait_seconds', 1e9),
              'sched_schedstats': end.get('sched_schedstats')}
    if reset:
        for label in ('runtime_seconds', 'timeslices', 'runqueue_wait_seconds'):
            result[label], unavailable[label] = None, 'counter reset'
    observed = bool(not reset and a and b and (a['runqueue_wait_ns'] > 0 or b['runqueue_wait_ns'] > 0
                                or b['timeslices'] > a['timeslices']))
    result['accounting_observed'] = observed
    if not observed:
        result['runqueue_wait_seconds'] = None
        unavailable.setdefault('runqueue_wait_seconds', 'runqueue accounting unconfirmed')
    result['runqueue_interpretation'] = 'recorded runnable wait; zero means no recorded increase'
    result['cpu_before'], result['cpu_after'] = start.get('cpu'), end.get('cpu')
    result['cpu_interpretation'] = ('last CPU at snapshots; not a trace of every migration'
                                    if level == 'full' else 'not sampled')
    a, b = (start.get('context_switches'), end.get('context_switches')) if same_thread else (None, None)
    for key in ('voluntary', 'involuntary'):
        label = key + '_context_switches'
        result[label] = difference(a, b, key, label)
    if not same_thread:
        unavailable['thread'] = 'native thread ID changed'
    result['cgroups'] = []
    previous = {row['path']: row for row in start.get('cgroups', [])}
    for row in end.get('cgroups', []):
        a, b = previous.get(row['path'], {}).get('cpu_stat'), row.get('cpu_stat')
        item = {'path': row['path'], 'scope': 'shared_cgroup'}
        for key, label, scale in (('nr_throttled', 'nr_throttled', 1),
                                  ('throttled_usec', 'throttled_seconds', 1e6)):
            full_label = row['path'] + ':' + label
            item[label] = difference(a, b, key, full_label, scale)
        result['cgroups'].append(item)
    result['cgroup_status'] = end.get('cgroup_status')
    result['cgroup_interpretation'] = 'shared group counters; do not sum ancestors or attribute solely to Planner'
    overheads = (row.get('probe_wall_seconds') for row in (start, end))
    result['probe_wall_seconds'] = float(sum(max(0., value) for value in overheads
        if isinstance(value, (float, int)) and math.isfinite(value)))
    result['unavailable'] = unavailable
    return result
