"""Navigation-controlled intro / alternating-leg loop / authored outro.

This is a reference generator, with no actor, ROS or motor output. Its preview
is speculative: generating the 0.9 s future window never advances live state.
"""
from __future__ import annotations

from copy import copy
from pathlib import Path
import hashlib
import json
import math

import numpy as np

from sonic_x2_policy import MUJOCO_JOINT_NAMES, validate_qpos

ASSET=Path(__file__).resolve().parents[1]/'config/motions/w3_3_forward.npz'


def _yaw(q):
    w,x,y,z=q[3:7]
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def _rotate_quat(quat,angle):
    w,x,y,z=quat
    c,s=math.cos(angle/2),math.sin(angle/2)
    return np.array([c*w-s*z,c*x-s*y,c*y+s*x,c*z+s*w])


def _blend(a,b,u):
    u=float(np.clip(u,0.,1.))
    u=u*u*u*(10.+u*(-15.+6.*u))
    result=a+(b-a)*u
    quat=b[3:7]
    if np.dot(a[3:7],quat)<0.:quat=-quat
    result[3:7]=a[3:7]+u*(quat-a[3:7])
    result[3:7]/=np.linalg.norm(result[3:7])
    return result


class AuthoredForward:
    """Play the startup once per run, loop legs, then finish at double support.

    Forward magnitudes select playback; the authored step length and timing
    are retained. Heading/yaw remain navigation controlled. A normal release
    finishes the current left/right pair before the source's ending; a hard
    stop is handled by the caller and must call cancel().
    """
    join_seconds=.8
    outro_join_seconds=.8
    max_yaw_rate=.6

    def __init__(self,asset=ASSET):
        asset=Path(asset)
        self.metadata=json.loads(asset.with_suffix('.json').read_text())
        if hashlib.sha256(asset.read_bytes()).hexdigest()!=self.metadata['asset_sha256']:
            raise ValueError('Authored forward reference checksum mismatch')
        with np.load(asset,allow_pickle=False) as data:
            if list(data['joint_names'])!=MUJOCO_JOINT_NAMES or float(data['fps'])!=50.:
                raise ValueError('Authored forward joint order / sample rate mismatch')
            self.segments={name:validate_qpos(data[name],name) for name in ('intro','loop','outro')}
            self.exit_seconds=float(data['loop_exit_frame'])*.02
        for segment in self.segments.values():
            if len(segment)<2 or np.linalg.norm(segment[0,:2])>1e-8:
                raise ValueError('Authored segments need a local zero translation origin')
            segment.flags.writeable=False
        if not 0.<self.exit_seconds<(len(self.segments['loop'])-1)*.02:
            raise ValueError('Invalid authored loop exit')
        # Every loop must preserve all joint angles and pelvis tilt/height.
        np.testing.assert_allclose(self.segments['loop'][0,2:],self.segments['loop'][-1,2:],atol=1e-6)
        self.phase='IDLE'
        self.events=[]
        self.last_time=None
        self.loop_count=0
        self.pending_stop=False

    @staticmethod
    def accepts(command):
        return command.motion_mode==18 and command.vx>1e-6 and abs(command.vy)<1e-6

    @property
    def active(self):
        return self.phase not in ('IDLE','DONE')

    @property
    def finished(self):
        return self.phase=='DONE'

    def cancel(self):
        self.phase='IDLE'
        self.last_time=None
        self.pending_stop=False

    def start(self,now,pose):
        pose=validate_qpos(pose,'authored start')
        if pose.shape!=(38,) or not math.isfinite(now):
            raise ValueError('Authored start needs one pose and a finite time')
        self.phase='JOIN';self.elapsed=0.;self.last_time=float(now)
        self.heading=_yaw(pose)
        self.world_xy=pose[:2].copy()
        self.previous_xy=np.zeros(2)
        self.seed=pose.copy();self.seed[:2]=0.
        self.seed[3:7]=_rotate_quat(self.seed[3:7],-self.heading)
        self.local_pose=self.seed.copy()
        self.loop_count=0;self.pending_stop=False
        self.events=[dict(event='join',time=now)]

    def _duration(self):
        if self.phase=='JOIN':return self.join_seconds
        if self.phase=='DONE':return math.inf
        return (len(self.segments[self.phase.lower()])-1)*.02

    def _sample(self):
        if self.phase=='JOIN':
            return _blend(self.seed,self.segments['intro'][0],self.elapsed/self.join_seconds)
        if self.phase=='DONE':return self.segments['outro'][-1].copy()
        segment=self.segments[self.phase.lower()]
        index=min(self.elapsed*50.,len(segment)-1.)
        first=int(index);last=min(first+1,len(segment)-1)
        amount=index-first
        result=segment[first]+amount*(segment[last]-segment[first])
        result[3:7]/=np.linalg.norm(result[3:7])
        if self.phase=='OUTRO' and self.elapsed<self.outro_join_seconds:
            # This also permits a release partway through the startup. Preserve
            # its exact served pose, instead of jumping to the end of a stride.
            xy=result[:2].copy()
            result=_blend(self.outro_seed,result,self.elapsed/self.outro_join_seconds)
            result[:2]=xy
        return result

    def _change(self,phase):
        if phase=='OUTRO':self.outro_seed=self.local_pose.copy()
        self.phase=phase;self.elapsed=0.;self.previous_xy=np.zeros(2)
        self.events.append(dict(event=phase.lower(),time=self.last_time,loop_count=self.loop_count))

    def _request(self,forward):
        if self.phase in ('IDLE','DONE','OUTRO'):return
        self.pending_stop=not forward
        if not forward and self.phase in ('JOIN','INTRO'):
            self._change('OUTRO')

    def _advance(self,dt,target_heading):
        if self.phase=='IDLE':raise ValueError('Authored forward is not started')
        error=math.atan2(math.sin(target_heading-self.heading),math.cos(target_heading-self.heading))
        old_heading=self.heading
        self.heading+=float(np.clip(error,-self.max_yaw_rate*dt,self.max_yaw_rate*dt))
        angle=(old_heading+self.heading)/2
        c,s=math.cos(angle),math.sin(angle)
        remaining=dt
        while remaining>1e-9:
            end=self._duration()
            exiting=(self.phase=='LOOP' and self.pending_stop and self.elapsed<=self.exit_seconds+1e-8)
            if exiting:end=self.exit_seconds
            amount=min(remaining,max(0.,end-self.elapsed))
            self.elapsed+=amount;remaining-=amount
            self.local_pose=self._sample()
            delta=self.local_pose[:2]-self.previous_xy
            self.world_xy=self.world_xy+np.array([c*delta[0]-s*delta[1],s*delta[0]+c*delta[1]])
            self.previous_xy=self.local_pose[:2].copy()
            if self.elapsed<end-1e-8:break
            if self.phase=='JOIN':self._change('INTRO')
            elif self.phase=='INTRO':self._change('LOOP')
            elif self.phase=='LOOP':
                if exiting:self._change('OUTRO')
                else:
                    self.loop_count+=1;self._change('LOOP')
            elif self.phase=='OUTRO':
                self._change('DONE')
                self.previous_xy=self.segments['outro'][-1,:2].copy()
            else:break
        result=self.local_pose.copy()
        result[:2]=self.world_xy
        result[3:7]=_rotate_quat(result[3:7],self.heading)
        return result

    def window(self,now,*,forward,target_heading,yaw_rate=0.):
        """Commit exactly now, then preview 45 future ticks on a private copy."""
        if self.last_time is None:raise ValueError('Start authored forward before sampling')
        if not all(math.isfinite(v) for v in (now,target_heading,yaw_rate)) or now<self.last_time-1e-8:
            raise ValueError('Authored forward clock/heading must be finite and monotonic')
        self._request(forward)
        dt=max(0.,now-self.last_time);self.last_time=float(now)
        current=self._advance(dt,target_heading)
        clone=copy(self)
        clone.events=[]
        clone.world_xy=self.world_xy.copy();clone.previous_xy=self.previous_xy.copy()
        rows=[current]
        for k in range(1,46):
            clone.last_time=now+k*.02
            rows.append(clone._advance(.02,target_heading+k*.02*yaw_rate))
        return np.asarray(rows)


class AuthoredUpperBody(AuthoredForward):
    """Overlay W3 waist/arms/head over an independent native walking window.

    Native planning owns the world root and all twelve leg joints. A normal
    release can therefore start the authored ending immediately, without
    waiting for the source clip's (unused) leg phase.
    """

    @staticmethod
    def accepts(command,*,heading_error=0.):
        # Turn-only starts use the same raised-arm pose as forward walking.
        return (command.motion_mode==18 and command.vx>=-1e-6 and abs(command.vy)<1e-6
                and (command.vx>1e-6 or abs(command.yaw_rate)>1e-6
                     or abs(heading_error)>math.radians(3.)))

    def _request(self,forward):
        if self.phase in ('IDLE','DONE','OUTRO'):return
        self.pending_stop=not forward
        if not forward:self._change('OUTRO')

    def release_from(self,pose,now=None):
        """Join a normal ending from a superseding hit's last served upper pose."""
        pose=validate_qpos(pose,'authored release pose')
        if pose.shape!=(38,):raise ValueError('Authored release needs one pose')
        if self.active:
            if now is not None:
                if not math.isfinite(now):raise ValueError('Authored release time must be finite')
                self.last_time=float(now)
            self.local_pose=self.local_pose.copy()
            self.local_pose[19:]=pose[19:]
            self._change('OUTRO')

    def apply(self,native,now,*,forward,target_heading,yaw_rate=0.):
        result=np.array(validate_qpos(native,'native walking window'),copy=True)
        if result.shape!=(46,38):
            raise ValueError('Authored upper body needs a 46x38 native window')
        upper=self.window(now,forward=forward,target_heading=target_heading,yaw_rate=yaw_rate)
        result[:,19:]=upper[:,19:]
        return result


def configure_mode1_legs(pipeline):
    """Keep selected mode18 for W3, condition native locomotion as mode1."""
    from dataclasses import dataclass,fields
    from sonic_g1_retarget_x2_planner import G1Intent,Reference

    base=getattr(pipeline,'reference_base',Reference)

    @dataclass(frozen=True)
    class Mode1LegIntent(G1Intent):
        @property
        def mode(self):
            if self.command.motion_mode==18:return 1 if self.moving else 0
            return super().mode

    class Mode1LegReference(base):
        def _motion_intent(self,intent):
            intent=super()._motion_intent(intent)
            if intent.command.motion_mode==18:
                return Mode1LegIntent(**{field.name:getattr(intent,field.name) for field in fields(G1Intent)})
            return intent

    pipeline.reference_base=Mode1LegReference
    pipeline.metadata['simulation_w3_mode1_legs']=dict(
        selected_mode=18,translation_mode=1,zero_translation_mode=0,
        lower_body='native G1 mode1 root and twelve leg joints; requested velocity and heading',
        upper_body='W3-3 startup/held upper pose/finish applied by the local reference publisher',
        scope='original SONIC local simulation only')
