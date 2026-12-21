"""Explicit scheduling for the resident G1 child, never the ROS parent.

Affinity is applied before model construction. Optional RR is scoped to one
plan and to the calling thread plus the ONNX session's identified workers.
Model loading, preparation, warmup and queue delivery remain ordinary priority.
"""
from contextlib import contextmanager
from copy import deepcopy
import os
from pathlib import Path
import resource
import threading
import time


_RT_BOUNDARY_SLEEP_SECONDS = .001
_RT_BOUNDARY_ATTEMPTS = 5


def _thread_ids():
    return {int(path.name) for path in Path('/proc/self/task').iterdir()}


def _physical_siblings(cpu):
    path = Path(f'/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list')
    try:
        result = set()
        for part in path.read_text().strip().split(','):
            ends = [int(value) for value in part.split('-')]
            result.update(range(ends[0], ends[-1] + 1))
        return result or {cpu}
    except (OSError, ValueError):
        return {cpu}


def _state(tid):
    policy = os.sched_getscheduler(tid)
    reset = getattr(os, 'SCHED_RESET_ON_FORK', 0)
    return dict(native_thread_id=tid,
                policy={os.SCHED_OTHER: 'OTHER', os.SCHED_RR: 'RR',
                        os.SCHED_FIFO: 'FIFO'}.get(policy & ~reset, str(policy)),
                priority=os.sched_getparam(tid).sched_priority,
                reset_on_fork=bool(policy & reset))


def _thread_run_state(tid):
    # A task name may itself contain spaces or ')'. State follows the last ')'.
    stat = Path(f'/proc/self/task/{tid}/stat').read_text()
    return stat.rsplit(')', 1)[1].split()[0]


def _block_at_rt_boundary(helper_tids, record):
    """Start a distinct RT work period without disabling the runaway limit.

    Linux resets rt.timeout in enqueue_task_rt(ENQUEUE_WAKEUP), not when
    sched_setscheduler restores OTHER. A queue wait under OTHER therefore
    cannot separate successive RT periods. Sleep with RR still in effect and
    observe a voluntary switch; sleep(0)/sched_yield would not suffice.

    ORT workers have spinning disabled. Check they are sleeping while promoted,
    so the next inference wakes them under RR too. A caller-only sleep cannot
    reset another thread's counter. This bounded wait occurs ONLY at a plan
    boundary, never inside inference/IK, and remains in the delivery budget.
    These are blocking observations, not a read of the private kernel counter.
    """
    started = time.monotonic()
    record.update(status='waiting', sleep_seconds_per_attempt=_RT_BOUNDARY_SLEEP_SECONDS,
                  attempts=0, main_voluntary_switches=0, helper_states=[])
    try:
        for attempt in range(_RT_BOUNDARY_ATTEMPTS):
            record['attempts'] = attempt + 1
            before = resource.getrusage(resource.RUSAGE_THREAD).ru_nvcsw
            time.sleep(_RT_BOUNDARY_SLEEP_SECONDS)
            switches = resource.getrusage(resource.RUSAGE_THREAD).ru_nvcsw - before
            helpers = [dict(native_thread_id=tid, state=_thread_run_state(tid))
                       for tid in helper_tids]
            record['helper_states'] = helpers
            record['main_voluntary_switches'] += switches
            if switches > 0 and all(row['state'] == 'S' for row in helpers):
                record['status'] = 'blocking_observed'
                return
        raise RuntimeError('Cannot establish Planner RT blocking boundary: '
                           f'main voluntary switches={record["main_voluntary_switches"]}, '
                           f'ONNX helper states={record["helper_states"]}')
    finally:
        record['wall_seconds'] = time.monotonic() - started
        if record['status'] != 'blocking_observed':
            record['status'] = 'failed'


class PlannerComputeScheduler:
    """Child-only opt-in scheduling; default construction changes no OS state."""
    def __init__(self, cpus=None, priority=0):
        if isinstance(priority, bool) or not isinstance(priority, int) or not 0 <= priority <= 9:
            raise ValueError('G1 Planner RT priority must be an integer in [0, 9]')
        if cpus is not None:
            if (not isinstance(cpus, (tuple, list)) or not cpus or
                    any(isinstance(cpu, bool) or not isinstance(cpu, int) or cpu < 0 for cpu in cpus)):
                raise ValueError('G1 Planner CPUs must be a nonempty list/tuple of nonnegative integers')
            cpus = set(cpus)
        if priority and cpus is None:
            raise ValueError('G1 Planner RT scheduling requires explicit --g1-planner-cpus')
        self.cpus, self.priority = cpus, priority
        self.main_tid = threading.get_native_id()
        self.compute_tids = (self.main_tid,)
        self.failed = False
        self._bound = False
        self._active = False
        self._last_plan = None
        self._rttime = None
        self._cpu_limit = None
        self._initial_scheduler = None
        if cpus is not None:
            if self.main_tid != os.getpid():
                raise RuntimeError('Planner CPU configuration must run in its child main thread')
            allowed = set(os.sched_getaffinity(0))
            if not cpus <= allowed:
                raise ValueError('G1 Planner CPUs must be within inherited allowed affinity '
                                 '(Tracker CPU and its siblings are excluded)')
            siblings = set().union(*(_physical_siblings(cpu) for cpu in cpus))
            if not allowed - siblings:
                raise ValueError('G1 Planner CPUs must leave another physical core for the parent/ROS')
            original = {}
            try:
                # Spawn can import libraries before entering this function.
                # Restrict their existing threads as well; later threads inherit.
                for tid in sorted(_thread_ids()):
                    try:
                        original[tid] = set(os.sched_getaffinity(tid))
                        os.sched_setaffinity(tid, cpus)
                    except ProcessLookupError:
                        original.pop(tid, None)
            except BaseException:
                for tid, affinity in original.items():
                    try:
                        os.sched_setaffinity(tid, affinity)
                    except ProcessLookupError:
                        pass
                raise

    def bind_threads(self, planner):
        """Bind only the native threads created by this exact ORT session."""
        if self._bound:
            raise RuntimeError('Planner compute threads already bound')
        workers = getattr(planner, 'onnx_worker_thread_ids', None)
        if self.priority:
            expected = getattr(planner, 'onnx_threads', None)
            if (not isinstance(expected, int) or isinstance(expected, bool) or expected < 1
                    or workers is None or len(set(workers)) != expected - 1):
                raise RuntimeError('Cannot identify exactly the G1 ONNX worker threads; '
                                   'Planner RT scheduling was not applied')
            if self.main_tid in workers or not set(workers) <= _thread_ids():
                raise RuntimeError('G1 ONNX worker thread identity is invalid or no longer live')
        self.compute_tids = (self.main_tid, *sorted(workers or ()))
        try:
            self._initial_scheduler = _state(self.main_tid)
        except (AttributeError, OSError):
            if self.priority:
                raise
            self._initial_scheduler = {'policy': 'unavailable', 'priority': None}
        if self.priority:
            for tid in self.compute_tids:
                state = _state(tid)
                if state['policy'] != 'OTHER' or state['priority'] != 0:
                    raise RuntimeError('Launch without chrt: G1 Planner threads must start at OTHER/0')
                if set(os.sched_getaffinity(tid)) != self.cpus:
                    raise RuntimeError('G1 Planner/ONNX thread affinity does not match requested CPUs')
            # Fail before preparation instead of discovering missing permission
            # at the first live plan. This path uses the user's existing limits.
            rtprio = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
            if rtprio != resource.RLIM_INFINITY and rtprio < self.priority:
                raise RuntimeError('G1 Planner RR requires an existing rtprio soft limit '
                                   f'>= {self.priority}; no scheduling permission was changed')
            current = resource.getrlimit(resource.RLIMIT_RTTIME)
            bounded = tuple(min(value, cap) if value != resource.RLIM_INFINITY else cap
                            for value, cap in zip(current, (750000, 1000000)))
            if min(bounded) <= 540000:
                raise RuntimeError('Existing RLIMIT_RTTIME is insufficient for the 540 ms '
                                   'Planner budget; the limit was not raised')
            resource.setrlimit(resource.RLIMIT_RTTIME, bounded)
            self._rttime = list(bounded)
            self._cpu_limit = list(resource.getrlimit(resource.RLIMIT_CPU))
        self._bound = True

    def description(self):
        return dict(requested_cpus=sorted(self.cpus) if self.cpus is not None else None,
                    requested_priority=self.priority,
                    requested_compute_policy='RR' if self.priority else 'unchanged',
                    compute_thread_ids=list(self.compute_tids),
                    onnx_worker_thread_ids=list(self.compute_tids[1:]),
                    initial_scheduler=deepcopy(self._initial_scheduler),
                    rttime_limit_us=self._rttime, cpu_limit_seconds=self._cpu_limit,
                    last_plan=deepcopy(self._last_plan),
                    scope='resident planner child: active plan only; parent/ROS/Tracker unchanged')

    @contextmanager
    def active(self):
        if not self._bound or self._active:
            raise RuntimeError('Planner scheduling requires bound threads and a nonnested plan')
        if self.priority and threading.get_native_id() != self.main_tid:
            raise RuntimeError('Planner RT plan must run in its bound child main thread')
        self._active = True
        record = dict(policy='RR' if self.priority else self._initial_scheduler['policy'],
                      priority=self.priority if self.priority else self._initial_scheduler['priority'],
                      requested_priority=self.priority, applied=not bool(self.priority),
                      compute_thread_ids=list(self.compute_tids),
                      cpu_affinity=sorted(self.cpus) if self.cpus is not None else None,
                      rttime_limit_us=self._rttime, cpu_limit_seconds=self._cpu_limit,
                      restored=False,
                      scope='active plan only',
                      policy_observation='verified during plan' if self.priority else
                                         'initialization snapshot; scheduling unchanged')
        promoted = []
        try:
            if self.priority:
                try:
                    # Sleeping ORT workers first. The caller is never RR while
                    # waiting on an unpromoted ordinary-priority ORT helper.
                    for tid in (*self.compute_tids[1:], self.main_tid):
                        before = _state(tid)
                        if before['policy'] != 'OTHER' or before['priority'] != 0:
                            raise RuntimeError('Planner thread scheduler changed outside plan scope')
                        os.sched_setscheduler(tid, os.SCHED_RR | os.SCHED_RESET_ON_FORK,
                                              os.sched_param(self.priority))
                        promoted.append(tid)
                        actual = _state(tid)
                        if actual['policy'] != 'RR' or actual['priority'] != self.priority:
                            raise RuntimeError('Planner RR request did not take effect')
                    record['threads'] = [_state(tid) for tid in self.compute_tids]
                    record['rttime_boundary'] = {}
                    _block_at_rt_boundary(self.compute_tids[1:], record['rttime_boundary'])
                    record['applied'] = True
                except BaseException as exc:
                    self.failed = True
                    record['error'] = f'{type(exc).__name__}: {exc}'
                    raise RuntimeError('G1 Planner RR scheduling failed; no normal-priority '
                                       f'fallback: {type(exc).__name__}: {exc}') from exc
            yield record
        finally:
            errors = []
            # Reverse promotion order restores the caller before its helpers.
            for tid in reversed(promoted):
                try:
                    # Linux permits unprivileged rtprio users to demote RR,
                    # but clearing RESET_ON_FORK requires CAP_SYS_NICE. Keep
                    # this protective child-only flag while restoring OTHER/0.
                    os.sched_setscheduler(tid, os.SCHED_OTHER | os.SCHED_RESET_ON_FORK,
                                          os.sched_param(0))
                    actual = _state(tid)
                    if (actual['policy'] != 'OTHER' or actual['priority'] != 0 or
                            not actual['reset_on_fork']):
                        raise RuntimeError(f'Planner thread {tid} failed to restore OTHER/0')
                except BaseException as exc:
                    errors.append(f'{tid}: {type(exc).__name__}: {exc}')
            record['restored'] = not bool(errors)
            record['restored_reset_on_fork'] = bool(promoted) and not bool(errors)
            record['restored_policy'] = (
                ('OTHER' if self.priority else self._initial_scheduler['policy'])
                if not errors else 'failed')
            self._active = False
            self._last_plan = deepcopy(record)
            if errors:
                self.failed = True
                raise RuntimeError('G1 Planner scheduling restore failed; child must exit: '
                                   + '; '.join(errors))
