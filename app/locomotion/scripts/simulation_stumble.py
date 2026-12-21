"""Simulation experiment: delay one leg for one beat, then rejoin walking.

This module changes a numeric reference only. It has no transport or hardware
interface. A caller must explicitly enable the experiment in a simulator.
"""
import math
import numpy as np


class StumbleBuilder:
    def __init__(self, model_path, processor):
        import mujoco
        self.mj=mujoco
        self.model=mujoco.MjModel.from_xml_path(str(model_path))
        self.data=mujoco.MjData(self.model)
        self.feet=[self.model.body(side+'_ankle_roll_link').id for side in ('left','right')]
        self.processor=processor

    def _feet(self, pose):
        self.data.qpos[:]=pose
        self.mj.mj_fwdPosition(self.model,self.data)
        return self.data.xpos[self.feet].copy()

    def build(self, nominal, previous, history, *, delay=.18, duration=.52, side=None):
        nominal=np.asarray(nominal,dtype=float)
        previous=np.asarray(previous,dtype=float)
        history=np.asarray(history,dtype=float)
        if (nominal.ndim!=2 or nominal.shape[1]!=38 or len(nominal)<73
                or previous.shape!=(38,) or history.shape!=(16,38)
                or not all(np.isfinite(x).all() for x in (nominal,previous,history))):
            raise ValueError('Stumble needs a full finite reference, previous pose and 0.3s history')
        if not math.isfinite(delay) or not .04<=delay<=.3 or not math.isfinite(duration) or not .3<=duration<=1.:
            raise ValueError('Invalid simulation stumble timing')
        if side not in (None,'left','right'):
            raise ValueError('Stumble side must be left or right')
        if side is None:
            feet=np.stack([self._feet(q) for q in nominal[:16:3]])
            # Choose the foot entering a swing in this reference, before its
            # step is delayed. This uses reference FK, not measured contact.
            score=np.max(feet[:,:,2],axis=0)-np.min(feet[0,:,2])
            selected=int(np.argmax(score))
        else:selected=('left','right').index(side)
        indices=np.arange(7+6*selected,13+6*selected)
        t=np.arange(len(nominal))*.02
        u=np.clip(t/duration,0.,1.)
        # Compact C2 bump: lag and its first two derivatives vanish at both
        # endpoints. Forward command, root and the other leg keep advancing.
        lag=delay*64*u**3*(1-u)**3
        source=np.vstack([history[:-1],nominal])
        source_t=(np.arange(len(source))-15)*.02
        desired=nominal.copy()
        for joint in indices:
            desired[:,joint]=np.interp(t-lag,source_t,source[:,joint])
        desired[0]=nominal[0]
        incoming=(nominal[0,7:]-previous[7:])/.02
        result,report=self.processor.process(desired,.02,incoming)
        if not np.array_equal(result[0],nominal[0]) or not np.array_equal(result[:,:7],nominal[:,:7]):
            raise RuntimeError('Stumble lost the committed anchor or changed root motion')
        others=[i for i in range(7,38) if i not in indices]
        if np.max(np.abs(result[:,others]-nominal[:,others]))>1e-8:
            raise RuntimeError('Stumble altered an unrelated joint')
        return dict(qpos=result,side=('left','right')[selected],duration=duration,peak_delay_seconds=delay,
            method='one-leg phase delay with smooth catch-up',
            joint_delta_max_rad=float(np.max(np.abs(result[:,indices]-nominal[:,indices]))),
            tail_joint_delta_max_rad=float(np.max(np.abs(result[t>=duration+.2,7:]-nominal[t>=duration+.2,7:]))),
            constraints=report,forward_command_preserved=True,root_trajectory_preserved=True,
            scope='simulation reference experiment; Tracker retains balance control')
