"""Simulation keyboard backward-velocity pulse; no blocking sleep or control output."""

class BriefStop:
    seconds=.2

    def __init__(self):
        self.saved=None;self.deadline=None;self.event=0

    @property
    def active(self):return self.saved is not None

    def begin(self, values, now):
        if self.active:return values
        self.event+=1
        self.saved={k:values[k] for k in ('vx','vy','yaw_rate')}
        self.deadline=now+self.seconds
        # Use ordinary X semantics to cancel an outstanding heading target.
        from operator_session import update_motion
        result=update_motion(values,'x')
        result.update(vx=-.3,vy=0.,yaw_rate=0.,brief_stop_event=self.event,brief_stop_active=True)
        return result

    def cancel(self, values):
        self.saved=None;self.deadline=None
        result=values.copy();result.update(brief_stop_event=self.event,brief_stop_active=False)
        return result

    def poll(self, values, now, allowed):
        if not self.active:return values
        if not allowed:
            result=self.cancel(values);result.update(vx=0.,vy=0.,yaw_rate=0.)
            return result
        if now+1e-9<self.deadline:return values
        saved=self.saved
        result=self.cancel(values);result.update(saved)
        return result
