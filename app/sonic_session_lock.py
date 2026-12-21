"""Serialize local SONIC sessions and request a verified old supervisor to stop."""
import fcntl
import json
import os
from pathlib import Path
import signal
import time
from contextlib import contextmanager


def _identity(pid):
    proc = Path('/proc') / str(pid)
    stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    return dict(pid=pid, start=stat[19], uid=proc.stat().st_uid,
                argv=os.fsdecode((proc / 'cmdline').read_bytes()))


@contextmanager
def replace_session(path, timeout=100.):
    """An occupied lock belongs to a live supervisor, not a port owner.

    Only signal the exact PID/start time/command recorded by the lock holder.
    Wait for the lock to be released before starting anything new.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a+') as lock:
        deadline = time.monotonic() + timeout
        requested = False
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise SystemExit(f'旧 SONIC 会话未释放 {path.name}，已取消启动')
                if not requested:
                    lock.seek(0)
                    try:
                        old = json.load(lock)
                        pid = int(old['pid'])
                        if pid <= 1 or pid == os.getpid():
                            raise SystemExit('旧会话 PID 无效，已取消启动')
                        fd = os.pidfd_open(pid)
                        try:
                            if old != _identity(pid) or old['uid'] != os.getuid():
                                raise SystemExit('旧会话身份无法核对，已取消启动')
                            print(f'请求旧 SONIC 会话 PID {pid} 正常退出，等待清理……', flush=True)
                            signal.pidfd_send_signal(fd, signal.SIGTERM)
                            requested = True
                        finally:
                            os.close(fd)
                    except (FileNotFoundError, ProcessLookupError, json.JSONDecodeError):
                        # Holder may be writing its identity or already exiting.
                        pass
                time.sleep(.2)
        lock.seek(0)
        lock.truncate()
        lock.write(json.dumps(_identity(os.getpid())))
        lock.flush()
        try:
            yield
        finally:
            lock.seek(0)
            lock.truncate()
            lock.flush()
