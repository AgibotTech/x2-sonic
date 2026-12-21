"""P-key fault injection: pause only this session's compute child, bounded to 2 s."""
import json
import os
from pathlib import Path
import signal
import threading
import time


def process_identity(pid):
    raw=(Path('/proc')/str(pid)/'stat').read_text()
    fields=raw[raw.rfind(')')+2:].split()
    return int(fields[1]),int(fields[19])  # parent PID and start ticks


class PlannerPauseTest:
    duration=2.

    def __init__(self,path):
        self.path=Path(path)
        self.lock=threading.RLock()
        self.pid=self.parent=self.start_ticks=self.fd=self.timer=None
        self.closed=False
        self.events=[]
        self.log_error=None

    @property
    def paused(self):
        with self.lock:return self.pid is not None

    def record(self,kind,**fields):
        self.events.append(dict(kind=kind,time=time.monotonic(),**fields))
        try:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            temporary=self.path.with_name(self.path.name+'.tmp')
            temporary.write_text(json.dumps(dict(paused=self.pid is not None,events=self.events),ensure_ascii=False)+'\n')
            temporary.replace(self.path)
        except OSError as exc:
            self.log_error=str(exc)  # Test diagnostics must not block resume/exit.

    def pause(self,pid,publisher_pid):
        with self.lock:
            if self.closed:return '暂停测试已关闭。'
            if self.pid is not None:return 'Planner 已在暂停测试中，不延长暂停。'
            if type(pid) is not int or type(publisher_pid) is not int or pid<=1 or pid in (os.getpid(),publisher_pid):
                raise ValueError('无效的 Planner 计算 PID')
            parent,start=process_identity(pid)
            if parent!=publisher_pid:raise ValueError('目标不是本会话 Publisher 的计算子进程')
            cmd=(Path('/proc')/str(pid)/'cmdline').read_bytes()
            if b'multiprocessing.spawn' not in cmd or b'--multiprocessing-fork' not in cmd:
                raise ValueError('目标不是 Planner spawn 计算子进程')
            fd=None
            if callable(getattr(os,'pidfd_open',None)) and callable(getattr(signal,'pidfd_send_signal',None)):
                fd=os.pidfd_open(pid)
                if process_identity(pid)!=(parent,start):
                    os.close(fd);raise ValueError('Planner PID 已变化，暂停被取消')
            self.pid,self.parent,self.start_ticks,self.fd=pid,parent,start,fd
            try:
                self._send(signal.SIGSTOP)
            except BaseException:
                self._clear();raise
            # Start the recovery timer before diagnostics: logging/terminal IO
            # must never turn the bounded test into an indefinite SIGSTOP.
            self.timer=threading.Timer(self.duration,self.resume)
            self.timer.daemon=True
            self.timer.start()
            self.record('pause',pid=pid,publisher_pid=publisher_pid,duration_seconds=self.duration)
            return f'测试：Planner 计算子进程 PID={pid} 暂停 2 秒，随后自动恢复；运动中规划超时将自动 X 回零。'

    def _send(self,sig):
        if self.fd is not None:
            signal.pidfd_send_signal(self.fd,sig)
        elif process_identity(self.pid)==(self.parent,self.start_ticks):
            os.kill(self.pid,sig)
        else:
            raise ProcessLookupError('Planner PID 已变化')

    def _clear(self):
        if self.fd is not None:os.close(self.fd)
        self.pid=self.parent=self.start_ticks=self.fd=None

    def resume(self,reason='timer'):
        with self.lock:
            if self.pid is None:return
            pid=self.pid
            try:
                self._send(signal.SIGCONT)
                kind='resume'
            except (ProcessLookupError,FileNotFoundError):
                kind='child_already_exited'
            finally:
                self._clear()
            self.record(kind,pid=pid,reason=reason)

    def close(self):
        with self.lock:
            self.closed=True
            if self.timer is not None:self.timer.cancel()
            self.resume(reason='session_exit')
