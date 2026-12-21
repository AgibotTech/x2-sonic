"""Authored hit references with smooth entry and recovery."""
from pathlib import Path
import hashlib
import json
import math

import numpy as np

from sonic_x2_policy import MUJOCO_JOINT_NAMES,validate_qpos

ASSET=Path(__file__).resolve().parents[1]/'config/motions/r1_1_hit.npz'


def smoothstep(value):
    value=np.clip(value,0.,1.)
    return value**3*(10.+value*(-15.+6.*value))


class AuthoredHit:
    """Preview never advances a hit; only each served current time commits it."""
    join_seconds=.8
    recovery_seconds=.8

    def __init__(self,asset=ASSET):
        asset=Path(asset)
        self.metadata=json.loads(asset.with_suffix('.json').read_text())
        if hashlib.sha256(asset.read_bytes()).hexdigest()!=self.metadata['asset_sha256']:
            raise ValueError('R1-1 hit reference checksum mismatch')
        with np.load(asset,allow_pickle=False) as data:
            if list(data['joint_names'])!=MUJOCO_JOINT_NAMES[12:] or float(data['fps'])!=50.:
                raise ValueError('R1-1 joint order / sample rate mismatch')
            self.upper=np.array(data['upper'],dtype=float,copy=True)
            self.source_start_seconds=float(data['source_start_seconds'])
            self.source_end_seconds=float(data['source_end_seconds'])
            self.source_seconds=self.source_end_seconds-self.source_start_seconds
            full=float(data['source_full_seconds'])
        if (self.upper.ndim!=2 or self.upper.shape[1]!=19 or len(self.upper)<2
                or not np.isfinite(self.upper).all()
                or not all(math.isfinite(v) for v in (self.source_start_seconds,self.source_end_seconds,full))
                or not 0.<=self.source_start_seconds<self.source_end_seconds
                or abs(2.*self.source_end_seconds-full)>1e-8):
            raise ValueError('R1-1 needs a finite first-half upper-body reference')
        self.play_seconds=(len(self.upper)-1)*.02
        if abs(self.play_seconds-self.source_seconds)>.02+1e-8:
            raise ValueError('R1-1 reference length does not match its first half')
        self.upper.flags.writeable=False
        self.duration=self.join_seconds+self.play_seconds+self.recovery_seconds
        self.phase='IDLE';self.last_time=None;self.event_id=0

    @property
    def active(self):
        return self.phase in ('JOIN','PLAY','RECOVER')

    @property
    def finished(self):return self.phase=='DONE'

    def start(self,now,pose,event_id):
        pose=validate_qpos(pose,'R1-1 starting pose')
        if (pose.shape!=(38,) or not math.isfinite(now)
                or type(event_id) is not int or not self.event_id<event_id<2**31):
            raise ValueError('R1-1 needs one pose, a finite time and a new event ID')
        if self.active:raise ValueError('R1-1 hit is already active')
        self.start_time=self.last_time=float(now)
        self.seed=pose[19:].copy();self.event_id=event_id;self.phase='JOIN'

    def cancel(self):
        self.phase='IDLE';self.last_time=None

    def apply(self,native,now):
        result=np.array(validate_qpos(native,'R1-1 nominal window'),copy=True)
        if (result.shape!=(46,38) or self.last_time is None or not math.isfinite(now)
                or now<self.last_time-1e-8):
            raise ValueError('R1-1 needs a 46x38 window and a monotonic clock')
        elapsed=now-self.start_time
        self.last_time=float(now)
        recover_at=self.join_seconds+self.play_seconds
        self.phase=('JOIN' if elapsed<self.join_seconds-1e-8 else
                    'PLAY' if elapsed<recover_at-1e-8 else
                    'RECOVER' if elapsed<self.duration-1e-8 else 'DONE')
        times=elapsed+np.arange(46)*.02
        for index,t in enumerate(times):
            if t<self.join_seconds:
                weight=smoothstep(t/self.join_seconds)
                result[index,19:]=self.seed+(self.upper[0]-self.seed)*weight
            elif t<recover_at:
                frame=(t-self.join_seconds)*50.
                low=min(int(frame),len(self.upper)-1);high=min(low+1,len(self.upper)-1)
                weight=frame-low
                result[index,19:]=self.upper[low]+weight*(self.upper[high]-self.upper[low])
            elif t<self.duration:
                weight=smoothstep((t-recover_at)/self.recovery_seconds)
                result[index,19:]=self.upper[-1]+weight*(result[index,19:]-self.upper[-1])
        return result


class FullBodyHit(AuthoredHit):
    """Play after stopping; return to standing at the action's final location.

    The caller retires the old walking packet and prepares a fresh plan after
    DONE. No old moving horizon is blended into this clip's root or legs.
    """

    def __init__(self,asset=ASSET):
        super().__init__(asset)
        with np.load(asset,allow_pickle=False) as data:
            if list(data['full_joint_names'])!=MUJOCO_JOINT_NAMES:
                raise ValueError('R1-1 full-body joint order mismatch')
            self.reference=np.array(validate_qpos(data['qpos'],'R1-1 full body'),copy=True)
        if self.reference.shape!=(len(self.upper),38):
            raise ValueError('R1-1 full-body and upper reference lengths disagree')
        self.reference.flags.writeable=False

    def start(self,now,pose,event_id):
        from sonic_authored_forward import _rotate_quat,_yaw
        super().start(now,pose,event_id)
        self.full_seed=np.array(pose,copy=True)
        delta=_yaw(pose)-_yaw(self.reference[0])
        c,s=math.cos(delta),math.sin(delta)
        self.world=self.reference.copy()
        xy=self.reference[:,:2]-self.reference[0,:2]
        self.world[:,:2]=xy@np.array([[c,s],[-s,c]])+self.full_seed[:2]
        self.world[:,3:7]=np.array([_rotate_quat(q,delta) for q in self.reference[:,3:7]])
        self.final_pose=self.full_seed.copy()
        self.final_pose[:2]=self.world[-1,:2]

    def window(self,now):
        from sonic_authored_forward import _blend
        if self.last_time is None or not math.isfinite(now) or now<self.last_time-1e-8:
            raise ValueError('Start R1-1 full body before sampling a monotonic clock')
        elapsed=now-self.start_time;self.last_time=float(now)
        recover_at=self.join_seconds+self.play_seconds
        self.phase=('JOIN' if elapsed<self.join_seconds-1e-8 else
                    'PLAY' if elapsed<recover_at-1e-8 else
                    'RECOVER' if elapsed<self.duration-1e-8 else 'DONE')
        result=[]
        for t in elapsed+np.arange(46)*.02:
            if t<self.join_seconds:
                pose=_blend(self.full_seed,self.world[0],t/self.join_seconds)
            elif t<recover_at:
                frame=(t-self.join_seconds)*50.
                low=min(int(frame),len(self.world)-1);high=min(low+1,len(self.world)-1)
                pose=self.world[low]+(frame-low)*(self.world[high]-self.world[low])
                pose[3:7]/=np.linalg.norm(pose[3:7])
            elif t<self.duration:
                pose=_blend(self.world[-1],self.final_pose,(t-recover_at)/self.recovery_seconds)
            else:pose=self.final_pose.copy()
            result.append(pose)
        return np.asarray(result)
