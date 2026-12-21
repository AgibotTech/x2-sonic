"""Simulation-only leg history reversal, generated off the publisher.

Legacy IK and native swing builders remain for comparisons. Save qpos to replay
the exact clip; generating again from the same inputs is deterministic.
"""
import math
import numpy as np


class BlockedStepBuilder:
    duration = 1.4

    def __init__(self, model_path, processor):
        import mujoco
        self.mj=mujoco
        self.model=mujoco.MjModel.from_xml_path(str(model_path))
        self.data=mujoco.MjData(self.model)
        self.processor=processor
        self.feet=[self.model.body(s+'_ankle_roll_link').id for s in ('left','right')]
        self.jacp=np.zeros((3,self.model.nv));self.jacr=self.jacp.copy()

    def feet_at(self, pose):
        self.data.qpos[:]=pose;self.mj.mj_fwdPosition(self.model,self.data)
        return self.data.xpos[self.feet].copy()

    def build_reverse_step(self, anchor, previous, history):
        """Reverse 0.3s of emitted leg references; anchor root position and upper joints."""
        from scipy.spatial.transform import Rotation, Slerp
        anchor=np.asarray(anchor,dtype=float);previous=np.asarray(previous,dtype=float)
        history=np.asarray(history,dtype=float)
        if anchor.shape!=(38,) or previous.shape!=(38,) or history.shape!=(16,38):
            raise ValueError('Reverse step requires a contiguous 16-frame history')
        if not np.isfinite(history).all() or not np.isfinite([anchor,previous]).all():
            raise ValueError('Reverse step requires finite poses')
        grid=np.arange(121)*.02
        result=np.repeat(anchor[None],len(grid),axis=0)
        rotation=Rotation.from_quat(history[:,[4,5,6,3]])
        alignment=Rotation.from_quat(anchor[[4,5,6,3]])*rotation[-1].inv()
        rotations=alignment*rotation
        orientation=Slerp(np.arange(16)*.02,rotations)
        for i,t in enumerate(grid):
            # Reverse time with zero endpoint speed; enter over 160ms.
            u=float(np.clip((t-.16)/.3,0,1));u=u*u*u*(10+u*(-15+6*u))
            source=.3*(1-u)
            sample=np.array([np.interp(source,np.arange(16)*.02,history[:,j]) for j in range(7,19)])
            a=float(np.clip(t/.16,0,1));a=a*a*(3-2*a)
            result[i,7:19]=(1-a)*anchor[7:19]+a*sample
            result[i,3:7]=orientation([source]).as_quat()[0,[3,0,1,2]]
        result[0]=anchor
        result,report=self.processor.process(result,.02,(anchor[7:]-previous[7:])/.02)
        feet=self.feet_at(anchor);w,x,y,z=anchor[3:7]
        yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        side=int(np.argmax(feet@np.array([math.cos(yaw),math.sin(yaw),0.])))
        return dict(qpos=result,duration=1.4,front_foot=('left','right')[side],
            method='reverse emitted forward leg history',history_seconds=.3,
            entry_seconds=.16,reverse_seconds=.3,constraints=report,
            root_backward_translation=False,front_foot_source='reference_fk',
            scope='simulation prototype; replay phase determines which foot retracts',
            source_history=history.tolist())

    def build_walk_step(self, anchor, previous, bank_path, strength=.9, front_foot=None):
        """One native backward-WALK swing; preserve the anchored upper joints."""
        from scipy.spatial.transform import Rotation
        anchor=np.asarray(anchor,dtype=float);previous=np.asarray(previous,dtype=float)
        if anchor.shape!=(38,) or previous.shape!=(38,) or not np.isfinite([anchor,previous]).all():
            raise ValueError('Blocked step requires finite current/previous 38-D poses')
        if not .8<=strength<=1.:raise ValueError('Invalid native step strength')
        feet=self.feet_at(anchor);w,x,y,z=anchor[3:7]
        yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));forward=np.array([math.cos(yaw),math.sin(yaw),0.])
        side=int(np.argmax(feet@forward)) if front_foot is None else ('left','right').index(front_foot);name=('left','right')[side]
        with np.load(bank_path,allow_pickle=False) as bank:template=bank[name].copy()
        tw,tx,ty,tz=template[0,3:7]
        tyaw=math.atan2(2*(tw*tz+tx*ty),1-2*(ty*ty+tz*tz))
        align=Rotation.from_euler('z',yaw-tyaw)
        nominal=np.array([-.235,0,0,.5,-.265,0]*2)
        grid=np.arange(121)*.02;result=np.repeat(anchor[None],121,axis=0)
        for i,t in enumerate(grid):
            if t<=.24:
                a=np.clip(t/.24,0,1);a=a*a*(3-2*a);sample=template[0]
            else:a=1.;sample=template[min(round((t-.24)/.02),len(template)-1)]
            goal=nominal+strength*(sample[7:19]-nominal)
            result[i,7:19]=(1-a)*anchor[7:19]+a*goal
            target_quat=(align*Rotation.from_quat(sample[[4,5,6,3]])).as_quat()[[3,0,1,2]]
            if target_quat@anchor[3:7]<0:target_quat=-target_quat
            mixed=(1-a)*anchor[3:7]+a*target_quat
            result[i,3:7]=mixed/np.linalg.norm(mixed)
        result[0]=anchor
        result,report=self.processor.process(result,.02,(anchor[7:]-previous[7:])/.02)
        return dict(qpos=result,duration=1.4,front_foot=name,
                    constraints=report,root_backward_translation=False,
                    method='single native backward WALK swing',strength=strength,
                    front_foot_source='simulation_feedback' if front_foot is not None else 'reference_fk',
                    scope='simulation prototype; actual stride depends on Tracker and initial state')

    def build(self, anchor, previous, *, retreat=.09, lift=.035, transfer=.018, roll=0., swing_seconds=.9):
        from scipy.interpolate import CubicSpline
        from scipy.spatial.transform import Rotation
        from scipy.optimize import least_squares
        mujoco=self.mj
        anchor=np.asarray(anchor,dtype=float);previous=np.asarray(previous,dtype=float)
        if anchor.shape!=(38,) or previous.shape!=(38,) or not np.isfinite([anchor,previous]).all():
            raise ValueError('Blocked step requires finite current/previous 38-D poses')
        if not .03<=retreat<=.12 or not .015<=lift<=.12 or not 0<=transfer<=.08 or not 0<=roll<=.15 or not .4<=swing_seconds<=.9:
            raise ValueError('Invalid blocked-step amplitude')
        limits=self.processor.limits
        if np.any(anchor[7:]<limits.lower-1e-7) or np.any(anchor[7:]>limits.upper+1e-7):
            raise ValueError('Blocked-step anchor outside reference limits')
        feet=self.feet_at(anchor)
        rotations=self.data.xmat[self.feet].reshape(2,3,3).copy()
        w,x,y,z=anchor[3:7]
        yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        forward=np.array([math.cos(yaw),math.sin(yaw),0.])
        front=int(np.argmax(feet@forward));support=1-front
        # No backwards root translation: decelerate a little forward travel.
        incoming=(anchor-previous)/.02
        speed=float(np.clip(incoming[:3]@forward,0.,.5))
        lateral=feet[support]-anchor[:3];lateral-=forward*(lateral@forward);lateral[2]=0
        lateral*=min(1.,transfer/max(np.linalg.norm(lateral),1e-9))
        roll_direction=-np.sign(lateral@np.array([-math.sin(yaw),math.cos(yaw),0.]))
        grid=np.arange(0,2.4+.001,.02)
        times=np.r_[np.arange(0,self.duration,.08),self.duration,2.4]
        poses=[];max_error=0.;q=anchor.copy()
        for t in times:
            u=float(np.clip((t-.30)/swing_seconds,0.,1.));a=u*u*u*(10+u*(-15+6*u))
            balance=np.clip(t/.35,0,1);balance=balance*balance*(3-2*balance)
            q[:3]=anchor[:3]+forward*(speed*.10*(1-math.exp(-t/.18)))+balance*lateral
            q[2]-=.02*balance
            q[3:7]=(Rotation.from_quat(anchor[[4,5,6,3]])*Rotation.from_euler('x',roll_direction*roll*balance)).as_quat()[[3,0,1,2]]
            desired=feet.copy();desired[front]-=forward*(retreat*a)
            desired[front,2]=(1-a)*feet[front,2]+a*min(feet[:,2])+lift*math.sin(math.pi*u)**2
            if t>0:
                def residual(legs):
                    q[7:19]=legs
                    self.data.qpos[:]=q;mujoco.mj_fwdPosition(self.model,self.data)
                    errors=[]
                    for i,body in enumerate(self.feet):
                        pos=self.data.xpos[body];rot=self.data.xmat[body].reshape(3,3)
                        orientation=Rotation.from_matrix(rotations[i]@rot.T).as_rotvec()
                        errors.extend([desired[i]-pos,.12*orientation])
                    return np.concatenate(errors)
                solved=least_squares(residual,q[7:19].copy(),bounds=(limits.lower[:12],limits.upper[:12]),
                                     max_nfev=30,ftol=1e-8,xtol=1e-7,gtol=1e-7)
                q[7:19]=solved.x
                max_error=max(max_error,float(np.max(np.linalg.norm(self.feet_at(q)-desired,axis=1))))
            poses.append(q.copy())
        raw=CubicSpline(times,np.array(poses),axis=0,bc_type='clamped')(grid)
        raw[0]=anchor
        result,report=self.processor.process(raw,.02,(anchor[7:]-previous[7:])/.02)
        # A static preview tail makes every published 0.9s future window valid.
        return dict(qpos=result,duration=self.duration,front_foot=('left','right')[front],
            retreat_m=retreat,lift_m=lift,ik_foot_error_max_m=max_error,
            transfer_m=transfer,roll_rad=roll,swing_seconds=swing_seconds,
            constraints=report,root_backward_translation=False,
            scope='reference FK; simulation prototype; no measured contact feedback')


def validate_event(value):
    if isinstance(value,bool) or not isinstance(value,int) or not 0<=value<2**31:
        raise ValueError('blocked_step_event must be a nonnegative int32')
    return value


def measured_front_foot(feedback, now):
    """Use fresh simulation state only; None lets the builder use reference FK."""
    try:
        stamp=float(feedback['time'])
        root=np.asarray(feedback['root'],dtype=float)
        feet=np.asarray(feedback['feet'],dtype=float)
        if not -.05<=now-stamp<=.2 or root.shape!=(7,) or feet.shape!=(2,3):return None
        if not np.isfinite(root).all() or not np.isfinite(feet).all():return None
        if not .99<=np.linalg.norm(root[3:7])<=1.01:return None
        w,x,y,z=root[3:7]
        yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        return ('left','right')[int(np.argmax(feet@np.array([math.cos(yaw),math.sin(yaw),0.])))]
    except (KeyError,TypeError,ValueError):return None


class ReverseHistory:
    """Contiguous emitted forward references plus the last usable 0.3s clip."""
    def __init__(self):
        from collections import deque
        self.frames=deque(maxlen=16);self.last_tick=None;self.saved=None

    def record(self, pose, tick, eligible):
        if not eligible or (self.last_tick is not None and tick!=self.last_tick+1):
            self.frames.clear()
        self.last_tick=tick
        if not eligible:return
        pose=np.asarray(pose,dtype=float)
        if pose.shape!=(38,) or not np.isfinite(pose).all():
            self.frames.clear();return
        self.frames.append(pose.copy())
        if len(self.frames)==16:
            clip=np.array(self.frames)
            if np.max(np.ptp(clip[:,7:19],axis=0))>.02:self.saved=clip

    def snapshot(self):
        return None if self.saved is None else self.saved.copy()
