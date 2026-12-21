"""Recoverable automatic X stop; no motor publishing and no planner compute."""
import json
import math
from pathlib import Path
import threading
import time
from publisher_io import LatestJsonWriter


class PlannerUnavailable(RuntimeError):
    pass


def planner_call(call, *args, **kwargs):
    try:
        return call(*args, **kwargs)
    except Exception as exc:
        raise PlannerUnavailable(f'{type(exc).__name__}: {exc}') from exc


class AutoStopRecovery:
    """Latch auto-X until two timely checks, then require a new command epoch."""
    budget = .54
    retry_seconds = 1.

    def __init__(self, path, *, async_status=False):
        self.path = Path(path)
        self.writer=LatestJsonWriter(self.path) if async_status else None
        self.recovery_id = 0
        self.active = False
        self.reason = ''
        self.state = 'ready'
        self.good_checks = 0
        self.retry_at = 0.
        self.events = []
        self._written = None
        self._write_at = -math.inf

    def enter(self, now, reason):
        first = not self.active
        if first:
            self.recovery_id += 1
        self.active = True
        self.reason = str(reason)
        self.state = 'returning'
        self.good_checks = 0
        self.retry_at = now
        self.record(now, 'auto_x' if first else 'recovery_fault', reason=self.reason)
        return first

    def record(self, now, kind, **values):
        self.events.append(dict(time=now, kind=kind, recovery_id=self.recovery_id, **values))

    def allows(self, message):
        return (not self.active and isinstance(message, dict)
                and type(message.get('planner_recovery_id', 0)) is int
                and message.get('planner_recovery_id', 0) == self.recovery_id)

    def probe_failed(self, now, reason):
        self.good_checks = 0
        self.state = 'waiting'
        self.reason = str(reason)
        self.retry_at = now + self.retry_seconds
        self.record(now, 'probe_failed', reason=self.reason)

    def probe_succeeded(self, now, elapsed):
        if not math.isfinite(elapsed) or elapsed > self.budget + 1e-9:
            self.probe_failed(now, f'recovery preparation took {elapsed:.3f}s; budget {self.budget:.2f}s')
            return False
        self.good_checks += 1
        self.record(now, 'probe_passed', elapsed_seconds=elapsed, consecutive=self.good_checks)
        if self.good_checks < 2:
            self.state = 'checking'
            self.retry_at = now
            return False
        self.active = False
        self.state = 'ready'
        self.record(now, 'ready')
        return True

    def write(self, now, worker_pid=None):
        values = dict(recovery_id=self.recovery_id, state=self.state, accepts_motion=not self.active,
                      reason=self.reason, consecutive_checks=self.good_checks, worker_pid=worker_pid)
        if values == self._written and now-self._write_at < 1.:
            return
        if self.writer:self.writer.submit(dict(values,time=now))
        else:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(self.path.name+'.tmp')
            temporary.write_text(json.dumps(dict(values, time=now), ensure_ascii=False)+'\n')
            temporary.replace(self.path)
        self._written, self._write_at = values, now


    def io_status(self):
        return self.writer.status() if self.writer else dict(mode='synchronous')

    def close(self):
        if self.writer:self.writer.close()


class WorkerRestarter:
    """Replace an exited compute child off the 50 Hz publication thread.

    An alive, slow child is NEVER stopped here: its outstanding result is
    drained before checks. The reference publisher and Tracker stay alive.
    """
    def __init__(self):
        self.thread = None
        self.result = self.error = None
        self.stopping = threading.Event()
        self.retry_at = 0.

    @property
    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, old, factory, initialize, now, expected_limits, *, scheduling_probe='off'):
        if self.busy or self.result is not None or now < self.retry_at:
            return
        self.error = None
        def restart():
            new = None
            try:
                old.close(grace_seconds=0.)
                if self.stopping.is_set():
                    return
                new = factory()
                init = new.submit('initialize', **initialize).result(timeout=180)
                if init['metadata']['reference_limits'] != expected_limits:
                    raise RuntimeError('Restarted planner changed reference limits')
                init['stage_profiling_setup']=new.submit('enable_stage_profiling',
                    scheduling_probe=scheduling_probe).result(timeout=30)
                if self.stopping.is_set():
                    new.close(grace_seconds=0.)
                else:
                    self.result = (new, init)
            except Exception as exc:
                if new is not None:
                    new.close(grace_seconds=0.)
                self.error = f'{type(exc).__name__}: {exc}'
                self.retry_at = time.monotonic()+5.
        self.thread = threading.Thread(target=restart, name='sonic_worker_recovery', daemon=True)
        self.thread.start()

    def close(self):
        self.stopping.set()
        if self.result is not None:
            self.result[0].close(grace_seconds=0.)
            self.result = None
