"""Configured zero-speed standing pose; references only, no motor command override."""
from pathlib import Path
import hashlib
import json
import math
import numpy as np
from sonic_x2_policy import MUJOCO_JOINT_NAMES

ROOT=Path(__file__).resolve().parents[1]
ASSET=ROOT/'config/zero_speed_reference.npz'
ZOMBIE_ASSET=ROOT/'config/zombie_zero_reference.json'

def load_zero_pose(model):
    metadata=json.loads(ASSET.with_suffix('.json').read_text())
    if hashlib.sha256(ASSET.read_bytes()).hexdigest()!=metadata['numeric_asset_sha256']:
        raise ValueError('Zero-speed reference checksum mismatch')
    with np.load(ASSET,allow_pickle=False) as data:
        if list(data['joint_names'])!=list(MUJOCO_JOINT_NAMES):
            raise ValueError('Zero-speed reference joint order mismatch')
        pose=np.array(data['qpos'],dtype=np.float64)
    bounds=np.array([model.joint(n).range for n in MUJOCO_JOINT_NAMES])
    if pose.shape!=(38,) or not np.isfinite(pose).all() or abs(np.linalg.norm(pose[3:7])-1)>1e-6:
        raise ValueError('Invalid zero-speed reference pose')
    if np.any(pose[7:]<bounds[:,0]) or np.any(pose[7:]>bounds[:,1]):
        raise ValueError('Zero-speed reference exceeds physical joint ranges')
    return pose,metadata

def preparation_profile(pose,model):
    import mujoco
    from sonic_real_core import load_gains
    gains=load_gains();target=pose[7:].copy()
    data=mujoco.MjData(model);data.qpos[:]=pose;mujoco.mj_forward(model,data)
    # Preparation retains gravity/Kp shoulder-roll clearance; the published
    # zero-speed joint reference remains the exact configured pose.
    for name in ('left_shoulder_roll_joint','right_shoulder_roll_joint'):
        i=MUJOCO_JOINT_NAMES.index(name);bias=float(data.qfrc_bias[6+i])
        target[i]+=bias/gains['standup_kp'][name]+math.copysign(.005,bias)
    bounds=np.array([model.joint(n).range for n in MUJOCO_JOINT_NAMES])
    target=np.clip(target,bounds[:,0],bounds[:,1])
    return dict(target=target.tolist(),root=pose[:7].tolist(),limits=bounds.tolist(),
        **{dst:[gains[src][n] for n in MUJOCO_JOINT_NAMES] for dst,src in
           [('stand_kp','standup_kp'),('stand_kd','standup_kd'),('damping_kd','damping_kd_map')]})

def yaw(pose):
    w,x,y,z=pose[3:7]
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def wrapped(value):return math.atan2(math.sin(value),math.cos(value))

def at_location(anchor,current):
    result=anchor.copy();result[:2]=current[:2]
    delta=wrapped(yaw(current)-yaw(anchor))
    c,s=math.cos(delta/2),math.sin(delta/2);w,x,y,z=anchor[3:7]
    result[3:7]=[c*w-s*z,c*x-s*y,c*y+s*x,c*z+s*w]
    return result


class StationaryReferences:
    """Choose startup standing or the simulation's mode24 idle arm pose."""
    def __init__(self,standing,position_bounds,asset=ZOMBIE_ASSET,*,require_first_motion=False,
                 hold_zombie_at_zero=True,relax_zombie_left_arm=False):
        self.motion_started = not require_first_motion
        self.hold_zombie_at_zero = bool(hold_zombie_at_zero)
        self.standing=np.array(standing,dtype=np.float64,copy=True)
        bounds=np.asarray(position_bounds,dtype=np.float64)
        if self.standing.shape!=(38,) or not np.isfinite(self.standing).all() or bounds.shape!=(31,2):
            raise ValueError('Standing reference needs a finite 38-D pose and 31 joint bounds')
        self.indices=ArmReferenceLimiter(MUJOCO_JOINT_NAMES).indices
        self.metadata=json.loads(Path(asset).read_text())
        source=ROOT/self.metadata['source_asset']
        if source.resolve().parent!=(ROOT/'config').resolve():
            raise ValueError('Zombie source frame must be a config asset')
        if hashlib.sha256(source.read_bytes()).hexdigest()!=self.metadata['source_asset_sha256']:
            raise ValueError('Zombie source frame checksum mismatch')
        with np.load(source,allow_pickle=False) as data:
            frame=np.asarray(data['qpos'],dtype=np.float64)
            if list(data['joint_names'])!=list(MUJOCO_JOINT_NAMES):
                raise ValueError('Zombie source joint order mismatch')
        if frame.shape!=(38,) or not np.isfinite(frame).all():
            raise ValueError('Zombie source frame must be finite 38-D qpos')
        joints=self.metadata['joints']
        names=[MUJOCO_JOINT_NAMES[i-7] for i in self.indices]
        if len(joints)!=14 or [j['name'] for j in joints]!=names:
            raise ValueError('Zombie zero reference must specify exactly 14 arm joints in MuJoCo order')
        values=np.asarray([j['position_rad'] for j in joints],dtype=np.float64)
        if not np.isfinite(values).all() or not np.array_equal(values,frame[self.indices]):
            raise ValueError('Zombie arm reference differs from its source frame')
        if np.any(values<bounds[self.indices-7,0]) or np.any(values>bounds[self.indices-7,1]):
            raise ValueError('Zombie zero reference exceeds joint bounds')
        self.zombie=self.standing.copy();self.zombie[self.indices]=values
        if relax_zombie_left_arm:
            from sonic_zombie_arms import relaxed_left_arm,LEFT_ARM_REST_TARGETS,LEFT_ARM_QPOS_INDICES
            self.zombie=relaxed_left_arm(self.zombie[None,:])[0]
            arm_bounds=bounds[LEFT_ARM_QPOS_INDICES-7]
            if (np.any(self.zombie[LEFT_ARM_QPOS_INDICES]<arm_bounds[:,0])
                    or np.any(self.zombie[LEFT_ARM_QPOS_INDICES]>arm_bounds[:,1])):
                raise ValueError('Relaxed zombie left arm exceeds joint bounds')
            self.metadata=dict(self.metadata,simulation_left_arm_rest=LEFT_ARM_REST_TARGETS.copy())
        self.standing.flags.writeable=False;self.zombie.flags.writeable=False

    def target(self,mode,anchor,*,enabled=True):
        pose=(self.zombie if self.hold_zombie_at_zero and enabled and mode==24
              and self.motion_started else self.standing)
        return at_location(pose,anchor)

    def motion_committed(self):
        """Latch only after a real motion reference was successfully published."""
        self.motion_started = True

    def source(self,pose):
        return 'zombie_zero' if np.array_equal(np.asarray(pose)[self.indices],self.zombie[self.indices]) else 'own_zero'

def blend_window(start,destination,elapsed,duration):
    """A bounded half-cosine return with actual 50 Hz future samples."""
    t=np.clip((elapsed+np.arange(46)*.02)/duration,0.,1.)
    alpha=.5-.5*np.cos(np.pi*t)
    result=(1-alpha[:,None])*start+alpha[:,None]*destination
    q=destination[3:7].copy()
    if np.dot(start[3:7],q)<0:q=-q
    result[:,3:7]=(1-alpha[:,None])*start[3:7]+alpha[:,None]*q
    result[:,3:7]/=np.linalg.norm(result[:,3:7],axis=1)[:,None]
    return result

class ArmReferenceLimiter:
    """Rate-limit arm references while preserving the 50 Hz preview window."""
    def __init__(self,joint_names,max_speed=.8,dt=.02):
        names=list(joint_names)
        self.indices=np.asarray([7+i for i,name in enumerate(names)
            if name.startswith(('left_shoulder_','right_shoulder_','left_elbow_',
                                 'right_elbow_','left_wrist_','right_wrist_'))],dtype=int)
        if len(self.indices)!=14 or max_speed<=0 or dt<=0:
            raise ValueError('Expected 14 arm joints and positive limiter settings')
        self.step=float(max_speed*dt)
        self.current=None

    def reset(self,pose):
        reference=np.asarray(pose)
        if reference.shape!=(38,) or not np.isfinite(reference).all():
            raise ValueError('Arm limiter reset needs a finite 38-D pose')
        self.current=reference[self.indices].copy()

    def preview(self,window,*,speed_scale=None):
        """Predict a window from the last committed pose without advancing it."""
        result=np.array(window,copy=True)
        if result.shape!=(46,38) or not np.isfinite(result).all() or self.current is None:
            raise ValueError('Arm preview needs a finite window and a reset limiter')
        scales=np.ones(46) if speed_scale is None else np.asarray(speed_scale,dtype=np.float64)
        if scales.shape!=(46,) or not np.isfinite(scales).all() or np.any((scales<0.)|(scales>1.)):
            raise ValueError('Arm speed scale needs 46 finite values in [0,1]')
        state=self.current.copy()
        for row,scale in zip(result,scales):
            target=row[self.indices]
            step=self.step*scale
            state=state+np.clip(target-state,-step,step)
            row[self.indices]=state
        return result


def smooth_arm_motion_start(window,rest_pose,joint_names,*,hold=.6,duration=1.4,dt=.02,elapsed=0.):
    """Suppress the transient idle-arm IK swing in the first motion horizon.

    Lower-body trajectory stays untouched. The arms hold their standing pose
    through the short initial G1/IK elbow peak, then join the motion reference.
    """
    reference=np.array(window,copy=True)
    rest=np.asarray(rest_pose)
    if reference.ndim!=2 or reference.shape[1]!=38 or rest.shape!=(38,):
        raise ValueError('Expected (N,38) motion and a 38-D rest pose')
    indices=ArmReferenceLimiter(joint_names).indices
    times=elapsed+np.arange(len(reference))*dt
    if not 0<=hold<duration:
        raise ValueError('Arm hold must be shorter than the blend duration')
    alpha=np.clip((times-hold)/(duration-hold),0.,1.)
    alpha=alpha*alpha*(3.-2.*alpha)
    reference[:,indices]=rest[indices][None,:]+alpha[:,None]*(reference[:,indices]-rest[indices][None,:])
    return reference

def transition_seconds(current,anchor,velocity_limits,*,minimum=.32,maximum=5.0,dt=.02):
    """Budget a half-cosine transition from all 31 joint speed limits."""
    speed=np.asarray(velocity_limits,dtype=np.float64)
    if np.asarray(current).shape!=(38,) or np.asarray(anchor).shape!=(38,):
        raise ValueError('Transition poses must be 38-D qpos')
    if speed.shape!=(31,) or not np.isfinite(speed).all() or np.any(speed<=0):
        raise ValueError('Transition joint velocity limits must be 31 positive values')
    delta=np.abs(np.asarray(current)[7:]-np.asarray(anchor)[7:])
    required=max(minimum,float(np.max((np.pi/2)*delta/speed)))
    if required>maximum+1e-9:
        raise ValueError(f'Transition needs {required:.2f}s for joint velocity limits; maximum {maximum:.2f}s')
    return math.ceil((required-1e-9)/dt)*dt

def stop_seconds(current,anchor):
    # Historical knee-only duration, retained for other callers.
    delta=max(abs(current[7+3]-anchor[7+3]),abs(current[7+9]-anchor[7+9]))
    return min(40,max(16,round(16*delta/.30)))*.02
