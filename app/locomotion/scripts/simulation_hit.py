"""Waist/elbow hit reference and a bounded simulation chest motor action.

Root, leg, shoulder, wrist and head references keep their nominal trajectories.
Both elbows briefly flex with the waist recoil through the normal arm reference
path. During simulation playback, only the three waist motors additionally blend
to the recoil reference with bias feedforward; gains and torque limits stay fixed.
There is no external force, state teleport or physical control interface.
"""
import math
import random
import numpy as np


def _smooth(value):
    value=np.clip(value,0.,1.)
    return value**3*(10.+value*(-15.+6.*value))


def hit_envelope(elapsed,duration=.52):
    """Fast recoil, short hold, smooth release; zero outside the action."""
    rise=min(.14,.14*duration/.52)
    hold=duration-min(.28,.24*duration/.52)
    return _smooth(np.asarray(elapsed)/rise)*(1.-_smooth((np.asarray(elapsed)-hold)/(duration-hold)))


def hit_motor_torque(base,policy_target,reference,kp,bias,limits,elapsed,duration=.52):
    """Only the caller's three waist motor torques; preserve inactive output."""
    arrays=[np.asarray(x,dtype=float) for x in (base,policy_target,reference,kp,bias,limits)]
    if any(x.shape!=(3,) or not np.isfinite(x).all() for x in arrays):
        raise ValueError('Hit motor action needs six finite three-vectors')
    base,target,reference,kp,bias,limits=arrays
    if (not math.isfinite(elapsed) or not math.isfinite(duration) or not .3<=duration<=1.
            or np.any(kp<0.) or np.any(limits<=0.)):
        raise ValueError('Invalid hit motor timing or limits')
    weight=float(hit_envelope(elapsed,duration))
    if weight==0.:return base.copy()
    return np.clip(base+weight*(kp*(reference-target)+bias),-limits,limits)


class HitPlayback:
    """One committed simulation clip; expired/cancelled IDs cannot revive."""
    def __init__(self):
        self.record=None;self.event_id=0;self.terminal_id=0

    def cancel(self):
        self.terminal_id=max(self.terminal_id,self.event_id);self.record=None

    def update(self,value):
        if not value:self.cancel();return False
        if not isinstance(value,dict):raise ValueError('Simulation hit state must be an object')
        event_id=value.get('event_id');active=value.get('active')
        if type(event_id) is not int or not 0<=event_id<2**31 or type(active) is not bool:
            raise ValueError('Invalid simulation hit event')
        if event_id<self.event_id:return False
        if not active:
            self.event_id=event_id;self.cancel();return False
        if event_id<=self.terminal_id or (self.record is not None and event_id==self.event_id):return False
        start=value.get('start_monotonic');duration=value.get('duration');fps=value.get('fps')
        if (type(start) not in (float,int) or not math.isfinite(start)
                or type(duration) not in (float,int) or not math.isfinite(duration) or not .3<=duration<=1.
                or fps!=50.):
            raise ValueError('Invalid simulation hit clip timing')
        frames=np.array(value.get('waist_reference'),dtype=float,copy=True)
        if (frames.ndim!=2 or frames.shape[1]!=3 or len(frames)<math.ceil(duration*50)+1
                or not np.isfinite(frames).all()):
            raise ValueError('Invalid simulation hit waist reference')
        frames.flags.writeable=False
        self.event_id=event_id;self.record=(float(start),float(duration),frames)
        return True

    def sample(self,now):
        if self.record is None:return None
        start,duration,frames=self.record;elapsed=float(now)-start
        if not math.isfinite(elapsed):self.cancel();return None
        if elapsed<0.:return None
        if elapsed>=duration:self.cancel();return None
        index=elapsed*50.;low=int(index);fraction=index-low
        reference=(1.-fraction)*frames[low]+fraction*frames[low+1]
        return reference,elapsed,duration


class HitReactionBuilder:
    def __init__(self,processor):
        self.processor=processor
        names=('waist_yaw_joint','waist_pitch_joint','waist_roll_joint',
               'left_elbow_joint','right_elbow_joint')
        self.joint_indices=np.array([processor.limits.names.index(name) for name in names])
        self.indices=7+self.joint_indices
        self.elbows=self.indices[3:]

    def build(self,nominal,previous,history,*,duration=.78,side=None,strength=1.4):
        nominal=np.asarray(nominal,dtype=float)
        previous=np.asarray(previous,dtype=float)
        history=np.asarray(history,dtype=float)
        if (nominal.ndim!=2 or nominal.shape[1]!=38 or len(nominal)<73
                or previous.shape!=(38,) or history.shape!=(16,38)
                or not all(np.isfinite(x).all() for x in (nominal,previous,history))):
            raise ValueError('Hit needs a full finite reference, previous pose and 0.3s history')
        if not math.isfinite(duration) or not .3<=duration<=1.:
            raise ValueError('Invalid hit duration')
        if side not in (None,'left','right'):
            raise ValueError('Hit side must be left or right')
        if not math.isfinite(strength) or not .25<=strength<=3.:
            raise ValueError('Hit strength must be 0.25..3.0')
        selection='random' if side is None else 'explicit'
        if side is None:side=random.choice(('left','right'))
        direction=1. if side=='right' else -1.
        desired=nominal.copy()
        t=np.arange(len(desired))*.02
        amount=strength*hit_envelope(t,duration)
        # Positive yaw turns left; negative pitch leans back; positive roll
        # leans right. Pick one side once for the complete recoil/recovery.
        # Both elbow joints flex toward negative angles, independent of side.
        offsets=amount[:,None]*np.deg2rad([-10.*direction,-10.,3.5*direction,-10.,-10.])
        desired[:,self.indices]+=offsets
        limits=self.processor.limits
        desired[:,self.indices]=np.clip(desired[:,self.indices],
            limits.lower[self.joint_indices],limits.upper[self.joint_indices])
        desired[0]=nominal[0]
        incoming=(nominal[0,7:]-previous[7:])/.02
        fitted,report=self.processor.process(desired,.02,incoming)
        # Commit only the three waist and two elbow columns, even if a
        # numerical fit perturbed another nominal column.
        result=nominal.copy()
        result[:,self.indices]=fitted[:,self.indices]
        if not np.array_equal(result[0],nominal[0]):
            raise RuntimeError('Hit reaction lost the committed first pose')
        tail=t>=duration+.2
        return dict(qpos=result,side=side,side_selection=selection,duration=duration,
            peak_delay_seconds=0.,leg_phase_delay_seconds=0.,
            method='random left/right waist twist, backward lean and bilateral elbow flexion',
            strength=strength,
            joint_delta_max_rad=float(np.max(abs(result[:,7:]-nominal[:,7:]))),
            tail_joint_delta_max_rad=float(np.max(abs(result[tail,7:]-nominal[tail,7:]))),
            root_recoil_max_m=0.,requested_root_pitch_max_rad=0.,leg_joint_delta_max_rad=0.,
            requested_waist_yaw_delta_max_rad=float(np.max(abs(offsets[:,0]))),
            requested_waist_pitch_delta_max_rad=float(np.max(abs(offsets[:,1]))),
            requested_waist_roll_delta_max_rad=float(np.max(abs(offsets[:,2]))),
            requested_elbow_flexion_max_rad=float(np.max(abs(offsets[:,3:]))),
            elbow_joint_delta_max_rad=float(np.max(abs(result[:,self.elbows]-nominal[:,self.elbows]))),
            constraints=report,constraint_commit_scope='waist yaw/pitch/roll and both elbows only',
            forward_command_preserved=True,root_trajectory_preserved=True,
            leg_reference_preserved=True,arm_head_reference_preserved=False,
            shoulder_wrist_head_reference_preserved=True,head_reference_preserved=True,
            external_force_used=False,motor_overlay_required=True,
            scope='waist/elbow reference plus bounded simulation waist motor action; nominal gait retained')
