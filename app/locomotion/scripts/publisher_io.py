"""Bounded latest-value status IO: the 50 Hz publisher never touches disk."""
import json
import math
from collections import deque
from pathlib import Path
import threading
import time


class LatestJsonWriter:
    def __init__(self,path):
        self.path=Path(path);self.pending=deque(maxlen=1);self.done=False;self.wake=threading.Event()
        self.writes=0;self.error='';self.max_io=0.
        self.thread=threading.Thread(target=self._run,name='sonic_status_writer',daemon=True)
        self.thread.start()

    def submit(self,value):
        # Attribute assignment under the GIL; no filesystem or contested lock.
        self.pending.append(value)
        self.wake.set()

    def _run(self):
        while True:
            self.wake.wait(.1);self.wake.clear()
            try:value=self.pending.popleft()
            except IndexError:value=None
            if value is not None:
                started=time.monotonic()
                try:
                    self.path.parent.mkdir(parents=True,exist_ok=True)
                    temporary=self.path.with_name(self.path.name+'.tmp')
                    temporary.write_text(json.dumps(value,ensure_ascii=False)+'\n')
                    temporary.replace(self.path);self.writes+=1;self.error=''
                except (OSError,ValueError) as exc:self.error=f'{type(exc).__name__}: {exc}'
                self.max_io=max(self.max_io,time.monotonic()-started)
            if self.done and not self.pending:return

    def status(self):
        return dict(mode='latest_value_background',writes=self.writes,error=self.error,max_io_ms=self.max_io*1000)

    def close(self):
        self.done=True;self.wake.set();self.thread.join(timeout=.25)


class LatestJsonReader:
    def __init__(self,path):
        self.path=Path(path);self.latest=({},-math.inf);self.error='';self.max_io=0.;self.stop=threading.Event()
        self.thread=threading.Thread(target=self._run,name='sonic_operator_status_reader',daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            started=time.monotonic()
            try:
                value=json.loads(self.path.read_text())
                if not isinstance(value,dict):raise ValueError('Operator status is not an object')
                # FSM time is the last PHASE CHANGE, not a heartbeat. A
                # successful background read refreshes this immutable snapshot.
                self.latest=(value,time.monotonic());self.error=''
            except (OSError,ValueError) as exc:self.error=f'{type(exc).__name__}: {exc}'
            self.max_io=max(self.max_io,time.monotonic()-started)
            self.stop.wait(.01)

    def snapshot(self,now):
        value,stamp=self.latest
        if type(stamp) not in (float,int) or not math.isfinite(stamp) or not -.05<=now-stamp<=.5:return {}
        return value

    def status(self):
        return dict(mode='latest_value_background',error=self.error,max_io_ms=self.max_io*1000)

    def close(self):
        self.stop.set();self.thread.join(timeout=.25)
