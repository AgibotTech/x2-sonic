"""Bounded 50 Hz wall-clock scheduling, without replaying missed slots."""
from collections import deque
import math


class ReferenceClock:
    period = .02
    # Ten missed 20 ms periods trigger auto-X in the publisher.
    soft_gap = .2
    # Hard send-gap limit leaves margin before Tracker's 500 ms watchdog.
    max_gap = .4

    def __init__(self, epoch, *, max_gap=None):
        self.epoch = float(epoch)
        self.selected_tick=-1
        if max_gap is not None:
            if not math.isfinite(max_gap) or not .1<=max_gap<=.4:raise ValueError("Invalid bounded publication budget")
            self.max_gap=float(max_gap)
        self.publication_recoveries=deque(maxlen=128)
        self.next_tick = 0
        self.last_send = None
        self.last_tick = None
        self.sent = self.skipped = 0
        self.max_wake_late = self.max_send_gap = self.max_sample_age = 0.
        self.recoveries = deque(maxlen=128)

    @property
    def due(self):
        return self.epoch + self.next_tick*self.period

    def send_gap(self, wall):
        return wall-(self.last_send if self.last_send is not None else self.epoch)

    def _check(self, wall):
        if not math.isfinite(wall) or wall < self.epoch:
            raise RuntimeError('Invalid reference monotonic clock')
        age = wall - (self.last_send if self.last_send is not None else self.epoch)
        if age > self.max_gap + 1e-9:
            raise RuntimeError(f'Reference publication gap exceeded {self.max_gap*1000:.0f} ms: {age*1000:.1f} ms')

    def select(self, wall):
        """Select only the current slot, keeping the original absolute epoch."""
        self._check(wall)
        expected = max(self.next_tick,self.selected_tick)
        late = max(0., wall-self.due)
        tick = max(expected, math.floor((wall-self.epoch)/self.period + 1e-8))
        skipped = tick-expected
        self.selected_tick=tick
        self.skipped += skipped
        self.max_wake_late = max(self.max_wake_late, late)
        if skipped:
            self.recoveries.append(dict(expected_tick=expected, selected_tick=tick,
                                        skipped=skipped, wake_late_ms=late*1000))
        return tick, self.epoch+tick*self.period

    def check_send(self, wall, tick):
        self._check(wall)
        if self.last_tick is not None and tick <= self.last_tick:
            raise RuntimeError('Reference frame index did not advance')
        sample_age = wall-(self.epoch+tick*self.period)
        if sample_age > self.max_gap + 1e-9:
            raise RuntimeError('Reference sample expired before publication')

    def committed(self, wall, tick):
        gap = wall-self.last_send if self.last_send is not None else 0.
        self.max_send_gap = max(self.max_send_gap, gap)
        self.max_sample_age = max(self.max_sample_age, wall-(self.epoch+tick*self.period))
        self.last_send, self.last_tick = wall, tick
        self.next_tick = tick+1
        self.sent += 1

    def report(self):
        return dict(period_ms=self.period*1000, max_allowed_send_gap_ms=self.max_gap*1000,
                    soft_auto_x_gap_ms=self.soft_gap*1000, publication_recoveries=list(self.publication_recoveries),
                    sent=self.sent, skipped_ticks=self.skipped,
                    max_wake_late_ms=self.max_wake_late*1000,
                    max_send_gap_ms=self.max_send_gap*1000,
                    max_sample_age_ms=self.max_sample_age*1000,
                    recent_recoveries=list(self.recoveries),
                    timeline='absolute monotonic 50 Hz grid; missed slots are skipped')
