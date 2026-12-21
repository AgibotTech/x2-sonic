"""Keep ordinary parent threads off explicitly reserved Planner cores.

Apply only after the resident Planner has initialized and pinned itself. This
changes affinity in this process, never the Planner, Tracker or system services.
Restoration supports sequential diagnostic phases in the same parent process.
"""
from copy import deepcopy
import os
from pathlib import Path
import threading


def _cpus(values, label):
    if (not isinstance(values, (list, tuple, set, frozenset)) or not values or
            any(isinstance(cpu, bool) or not isinstance(cpu, int) or cpu < 0 for cpu in values)):
        raise ValueError(f'{label} must contain nonnegative integer CPU IDs')
    return set(values)


def _tasks():
    return {int(path.name) for path in Path('/proc/self/task').iterdir()}


def _thread_identity(tid):
    # TIDs can eventually be reused. Match starttime before restoring an old
    # per-thread pin; a replacement thread receives the original main mask.
    stat = Path(f'/proc/self/task/{tid}/stat').read_text()
    return int(stat.rsplit(')', 1)[1].split()[19])


def _verify_child_process(pid):
    rows = dict(line.split(':', 1) for line in Path(f'/proc/{pid}/status').read_text().splitlines()
                if ':' in line)
    if int(rows['Tgid']) != pid or int(rows['PPid']) != os.getpid():
        raise ValueError('Planner worker must be a direct child process, not a parent thread')


def _siblings(cpu):
    path = Path(f'/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list')
    try:
        result = set()
        for part in path.read_text().strip().split(','):
            ends = part.split('-')
            if len(ends) not in (1, 2) or not all(value.isdigit() for value in ends):
                raise ValueError('invalid CPU sibling list')
            first, last = int(ends[0]), int(ends[-1])
            if first > last or last-first > 4096:
                raise ValueError('invalid CPU sibling range')
            result.update(range(first, last+1))
        if cpu not in result:
            raise ValueError('sibling list excludes its own CPU')
        return result
    except (OSError, ValueError) as exc:
        raise RuntimeError(f'Cannot verify physical siblings for Planner CPU {cpu}: {exc}') from exc


class ParentCPUReservation:
    """Explicit reversible reservation within this program, not OS isolation."""
    def __init__(self, planner_cpus, worker_pid, worker_affinity):
        self.planner_cpus = _cpus(planner_cpus, 'Planner CPUs')
        self.worker_affinity = _cpus(worker_affinity, 'Planner worker affinity')
        if (isinstance(worker_pid, bool) or not isinstance(worker_pid, int) or
                worker_pid <= 0 or worker_pid == os.getpid()):
            raise ValueError('Planner worker PID must identify a different live process')
        if self.worker_affinity != self.planner_cpus:
            raise ValueError('Reported Planner worker affinity does not match requested CPUs')
        self.worker_pid = worker_pid
        self._original = {}
        self._identities = {}
        self._before = None
        self._initial_tasks = set()
        self._report = dict(requested_planner_cpus=sorted(self.planner_cpus),
                            worker_pid=worker_pid, before_cpus=None,
                            excluded_cpus=[], excluded_siblings=[], parent_cpus=None,
                            applied=False, restored=False,
                            scope='current parent process threads only; not OS-exclusive CPU isolation')

    def report(self):
        return deepcopy(self._report)

    @staticmethod
    def _main_thread_only():
        if threading.get_native_id() != os.getpid():
            raise RuntimeError('Parent CPU reservation must be managed from the parent main thread')

    def _restore_masks(self):
        errors = []
        for tid in sorted(_tasks()):
            try:
                identity = _thread_identity(tid)
                target = (self._original[tid] if tid in self._original and
                          self._identities[tid] == identity else self._before)
                if target is None:
                    continue
                os.sched_setaffinity(tid, target)
                if set(os.sched_getaffinity(tid)) != target:
                    raise RuntimeError('restored affinity differs from its original mask')
            except (ProcessLookupError, FileNotFoundError):
                pass  # Exited threads are never recreated or waited upon.
            except Exception as exc:
                errors.append(f'{tid}: {type(exc).__name__}: {exc}')
        return errors

    def apply(self):
        self._main_thread_only()
        if self._report['applied'] and not self._report['restored']:
            return self.report()
        if self._report['restored']:
            raise RuntimeError('Create a fresh parent CPU reservation for a new diagnostic phase')
        if not all(hasattr(os, name) for name in ('sched_getaffinity', 'sched_setaffinity')):
            raise RuntimeError('Parent CPU reservation requires Linux CPU affinity support')
        before = set(os.sched_getaffinity(0))
        _verify_child_process(self.worker_pid)
        actual_worker = set(os.sched_getaffinity(self.worker_pid))
        if actual_worker != self.planner_cpus:
            raise RuntimeError('Actual Planner worker affinity does not match requested CPUs')
        if not self.planner_cpus <= before:
            raise ValueError('Planner CPUs must be within the original parent CPU allocation')
        siblings = set().union(*(_siblings(cpu) for cpu in self.planner_cpus))
        excluded = before & siblings
        remaining = before - siblings
        if not remaining:
            raise ValueError('Planner reservation must leave a separate physical core for the parent')

        initial_tasks = _tasks()
        originals, identities = {}, {}
        # Preflight existing threads so an explicitly pinned parent thread is
        # never silently broadened or moved outside its original affinity.
        for tid in sorted(initial_tasks):
            try:
                identity = _thread_identity(tid)
                original = set(os.sched_getaffinity(tid))
            except (ProcessLookupError, FileNotFoundError):
                continue
            if not original & remaining:
                raise ValueError(f'Parent thread {tid} has no allowed CPU outside Planner reservation')
            originals[tid] = original
            identities[tid] = identity
        self._before, self._initial_tasks = before, initial_tasks
        self._original, self._identities = originals, identities
        self._report.update(before_cpus=sorted(before), excluded_cpus=sorted(excluded),
                            excluded_siblings=sorted(siblings), parent_cpus=sorted(remaining),
                            original_thread_count=len(self._original))
        handled = set()
        try:
            # Main first ensures its subsequently spawned threads inherit the
            # reduced set. Recheck briefly for threads born during application.
            main = os.getpid()
            for _ in range(5):
                pending = _tasks() - handled
                if not pending:
                    self._report['applied'] = True
                    return self.report()
                for tid in sorted(pending, key=lambda value: (value != main, value)):
                    try:
                        current = set(os.sched_getaffinity(tid))
                        target = current & remaining
                        if not target:
                            raise RuntimeError(f'Parent thread {tid} has no CPU outside Planner reservation')
                        os.sched_setaffinity(tid, target)
                        if set(os.sched_getaffinity(tid)) != target:
                            raise RuntimeError(f'Parent thread {tid} affinity request did not take effect')
                    except ProcessLookupError:
                        pass
                    handled.add(tid)
            raise RuntimeError('Parent threads kept changing during CPU reservation')
        except BaseException as exc:
            self._report['apply_error'] = f'{type(exc).__name__}: {exc}'
            errors = self._restore_masks()
            self._report['restored'] = not bool(errors)
            if errors:
                self._report['restore_errors'] = errors
                raise RuntimeError('Parent CPU reservation failed and rollback was incomplete: '
                                   + '; '.join(errors)) from exc
            raise

    def restore(self):
        self._main_thread_only()
        if self._report['restored']:
            return self.report()
        if self._before is None:
            self._report['restored'] = True
            return self.report()
        errors = self._restore_masks()
        self._report['restored'] = not bool(errors)
        if errors:
            self._report['restore_errors'] = errors
            raise RuntimeError('Parent CPU affinity restoration failed: ' + '; '.join(errors))
        self._report.pop('restore_errors', None)
        return self.report()
