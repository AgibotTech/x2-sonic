#!/usr/bin/env python3
"""MuJoCo ROS transport with the original preparation/handoff harness."""
from pathlib import Path
import argparse
import json
import sys
import signal
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent / 'gear_sonic_deploy/scripts'))
import x2_mujoco_ros_bridge as bridge
from publisher_io import LatestJsonWriter,LatestJsonReader
from simulation_hit import HitPlayback,hit_motor_torque

def main():
    p=argparse.ArgumentParser(add_help=False)
    p.add_argument('--operator-state',type=Path,required=True)
    p.add_argument('--operator-profile',type=Path,required=True)
    p.add_argument('--initial-yaw-deg',type=float)
    p.add_argument('--terrain-slope-deg',type=float,default=0.)
    p.add_argument('--terrain-reference-adapted',action='store_true')
    p.add_argument('--hit-state',type=Path)
    p.add_argument('--supermimic-bundle',type=Path)
    p.add_argument('--record-motion',action='store_true')
    p.add_argument('--jijia-06-limits',type=Path)
    p.add_argument('--jijia-planner-status',type=Path)
    p.add_argument('--jijia-limit-blend-seconds',type=float,default=.8)
    options,rest=p.parse_known_args()
    if not np.isfinite(options.terrain_slope_deg) or abs(options.terrain_slope_deg)>=90.:
        p.error('Terrain slope must be finite and between -90 and 90 degrees')
    if options.jijia_06_limits and (not options.jijia_planner_status or options.supermimic_bundle):
        p.error('06 PD target limits require the SONIC simulation planner status')
    profile=json.loads(options.operator_profile.read_text())
    model=ROOT/'gear_sonic/data/assets/robot_description/mjcf/x2_ultra.xml'
    sm_meta=None
    if options.supermimic_bundle:
        from supermimic_policy import load_bundle
        from supermimic_bridge import (configure_xml,reset_bridge,apply_native_pd,
            configure_control_loop,step_control_loop,contact_feedback)
        sm_meta=load_bundle(options.supermimic_bundle)
        model=Path(sm_meta['mjcf'])
    xml=ET.parse(model); root=xml.getroot()
    if sm_meta:configure_xml(xml,model)
    compiler=root.find('compiler')
    for attr in ('meshdir','texturedir'):
        if compiler.get(attr): compiler.set(attr,str((model.parent/compiler.get(attr)).resolve()))
    pose=profile['root']
    ET.SubElement(root.find('worldbody'),'body',name='deployment_support_frame',mocap='true',
        pos=' '.join(map(str,pose[:3])),quat=' '.join(map(str,pose[3:])))
    equality=root.find('equality')
    if equality is None:equality=ET.SubElement(root,'equality')
    ET.SubElement(equality,'weld',name='deployment_support',body1='pelvis',
        body2='deployment_support_frame',relpose='0 0 0 1 0 0 0',active='true',solref='0.02 1')
    original_gravcomp={body.get('name'):float(body.get('gravcomp','0')) for body in root.findall('worldbody//body')}
    for body in root.findall('worldbody//body'):body.set('gravcomp','1')
    compiled=options.operator_state.parent/'simulation_supported.xml'
    xml.write(compiled,encoding='unicode')

    class SupportedBridge(bridge.X2MujocoRosBridge):
        def __init__(self,args):
            super().__init__(args)
            self.support_id=self.mj_model.body('deployment_support_frame').mocapid[0]
            self.support_eq=self.mj_model.equality('deployment_support').id
            # Retain the spawn heading; the preparation asset specifies only tilt.
            current=self.mj_data.qpos[:7].copy()
            if options.initial_yaw_deg is not None:
                if not np.isfinite(options.initial_yaw_deg):raise ValueError('Invalid initial yaw')
                current[3:7]=Rotation.from_euler('z',options.initial_yaw_deg,degrees=True).as_quat()[[3,0,1,2]]
            target=np.asarray(profile['root'],dtype=np.float64)
            current_yaw=Rotation.from_quat(current[[4,5,6,3]]).as_euler('xyz')[2]
            target_yaw=Rotation.from_quat(target[[4,5,6,3]]).as_euler('xyz')[2]
            target[3:7]=(Rotation.from_euler('z',current_yaw-target_yaw)*
                         Rotation.from_quat(target[[4,5,6,3]])).as_quat()[[3,0,1,2]]
            self.mj_data.qpos[:7]=target
            if options.terrain_reference_adapted:
                self.mj_data.qpos[self.qpos_adr]=np.asarray(profile['target'],dtype=float)
            if sm_meta:reset_bridge(self,sm_meta,profile)
            bridge.mujoco.mj_forward(self.mj_model,self.mj_data)
            from simulation_terrain import configure_slope
            prepared=None
            if options.terrain_slope_deg:
                prepared=self.mj_data.qpos.copy()
                prepared[self.qpos_adr]=np.asarray(profile['target'],dtype=float)
            self.terrain=configure_slope(self.mj_model,self.mj_data,options.terrain_slope_deg,
                prepared_qpos=prepared,fixed_floor_z=0. if options.terrain_reference_adapted else None)
            (options.operator_state.parent/'terrain.json').write_text(json.dumps(self.terrain,indent=2)+'\n')
            if self.terrain['enabled']:
                floor=root.find("worldbody/geom[@name='floor']")
                floor.set('pos',' '.join(map(str,self.terrain['floor_position'])))
                for attribute in ('euler','axisangle','xyaxes','zaxis'):floor.attrib.pop(attribute,None)
                floor.set('quat',' '.join(map(str,self.terrain['floor_quaternion_wxyz'])))
                xml.write(compiled,encoding='unicode')
                print(f"[sim] 地形坡度 {options.terrain_slope_deg:g}°（负数下坡）；沿机器人初始朝向 {self.terrain['initial_heading_degrees']:g}°；坡面固定。",flush=True)
            self.support_start=self.mj_data.qpos[:7].copy()
            self.mj_data.mocap_pos[self.support_id]=self.support_start[:3]
            self.mj_data.mocap_quat[self.support_id]=self.support_start[3:]
            self.support_state={};self.next_state_read=0.;self.support_released=False
            self.feedback=LatestJsonWriter(options.operator_state.parent/'simulation_feedback.json')
            self.next_feedback=0.
            self.motion_trace=[]
            self.foot_ids=[self.mj_model.body(side+'_ankle_roll_link').id for side in ('left','right')]
            self.hit_reader=LatestJsonReader(options.hit_state) if options.hit_state else None
            self.hit_playback=HitPlayback();self.hit_motor_ticks=0;self.hit_error=''
            self.hit_waist=np.array([12,13,14])
            self.target_limiter=self.limit_reader=None
            self.limit_trace=[];self.next_limit_record=0.
            if options.jijia_06_limits:
                from jijia_target_limits import Jijia06TargetLimits
                self.target_limiter=Jijia06TargetLimits(json.loads(options.jijia_06_limits.read_text()),
                    self.eval_x2.DEFAULT_DOF,options.jijia_limit_blend_seconds)
                self.limit_reader=LatestJsonReader(options.jijia_planner_status)
                limits=self.target_limiter.bounds
                groups=' / '.join(f'{name}±{limits[index]:g}' for name,index in
                    [('腿',0),('腰',12),('臂',15),('头',29)] if limits[index]>0.)
                print(f'[sim] 06 PD目标限幅：{groups} rad；其余组直通，仅06及其衔接。',flush=True)
            if sm_meta:configure_control_loop(self,sm_meta)
            signal.signal(signal.SIGINT,lambda *_:self._stop.set())
            signal.signal(signal.SIGTERM,lambda *_:self._stop.set())

        def _print_banner(self):
            if not sm_meta:return super()._print_banner()
            # The original driver is paced per control tick; report the actual
            # native physics timestep separately from that scheduling period.
            period=self.args.sim_dt
            self.args.sim_dt=self.mj_model.opt.timestep
            try:super()._print_banner()
            finally:self.args.sim_dt=period
            print('[sim] SuperMimic: 20 native 1 ms PD substeps per 20 ms control/state tick',flush=True)

        def _sim_step_once(self,state_period_steps,imu_period_steps,viewer=None):
            if not sm_meta:return super()._sim_step_once(state_period_steps,imu_period_steps,viewer)
            step_control_loop(self,viewer)

        def run(self):
            try:super().run()
            finally:
                self.feedback.close()
                if self.hit_reader:self.hit_reader.close()
                if self.limit_reader:self.limit_reader.close()
                with self.cmd_lock:
                    result=dict(support_released=self.support_released,
                        terrain=self.terrain,
                        last_kp=self._kp.tolist(),last_kd=self._kd.tolist(),
                        command_count=self._cmd_count,hit_motor_ticks=self.hit_motor_ticks,
                        hit_motor_error=self.hit_error)
                    if self.target_limiter:result['jijia_06_target_limits']=self.target_limiter.report()
                    if sm_meta:
                        result.update(tracker='supermimic',native_pd=True,mjcf=sm_meta['mjcf'],
                            physics_dt=float(self.mj_model.opt.timestep),control_dt=self.args.sim_dt,
                            native_substeps=self._sm_substeps,sim_seconds=float(self.mj_data.time))
                        np.savez_compressed(options.operator_state.parent/'bridge_contact.npz',
                            columns=['sim_time','root_z','left_sole_z','right_sole_z',
                                     'left_normal_force','right_normal_force','left_contacts','right_contacts'],
                            trace=np.asarray(self._sm_contact_trace))
                (options.operator_state.parent/'bridge_result.json').write_text(json.dumps(result)+'\n')
                if self.motion_trace:
                    np.savez_compressed(options.operator_state.parent/'bridge_motion.npz',
                        time=np.asarray([r[0] for r in self.motion_trace]),
                        qpos=np.asarray([r[1] for r in self.motion_trace]),
                        support_released=np.asarray([r[2] for r in self.motion_trace]))
                if self.limit_trace:
                    np.savez_compressed(options.operator_state.parent/'bridge_target_limits.npz',
                        time=np.array([r[0] for r in self.limit_trace]),
                        factor=np.array([r[1] for r in self.limit_trace]),
                        raw_target=np.array([r[2] for r in self.limit_trace]),
                        applied_target=np.array([r[3] for r in self.limit_trace]),
                        clip=np.array([r[4] for r in self.limit_trace],dtype=str),
                        phase=np.array([r[5] for r in self.limit_trace],dtype=str))

        def _filter_pd_target(self,target_pos):
            if self.target_limiter is None:return target_pos
            now=time.monotonic();state=self.limit_reader.snapshot(now)
            previous=self.target_limiter.requested
            factor=self.target_limiter.update(now,state,operator_active=self.support_state.get('phase')==4)
            if previous!=self.target_limiter.requested:
                print('[sim] 06 PD目标限幅：'+('平滑启用' if self.target_limiter.requested else '平滑退出'),flush=True)
            result=self.target_limiter.apply(target_pos)
            if now>=self.next_limit_record:
                self.next_limit_record=now+.02
                self.limit_trace.append((now,factor,target_pos.copy(),result.copy(),state.get('clip') or '',state.get('phase') or ''))
            return result

        def _apply_pd(self):
            if sm_meta:
                apply_native_pd(self)
                return
            super()._apply_pd()
            if self.hit_reader is None:return
            now=time.monotonic()
            try:
                self.hit_playback.update(self.hit_reader.snapshot(now))
                if self.support_state.get('phase')!=4:
                    self.hit_playback.cancel();return
                sample=self.hit_playback.sample(now)
                if sample is None:return
                reference,elapsed,duration=sample;indices=self.hit_waist
                with self.cmd_lock:
                    target=self._target_pos[indices].copy();kp=self._kp[indices].copy()
                actuators=self.act_idx[indices]
                self.mj_data.ctrl[actuators]=hit_motor_torque(
                    self.mj_data.ctrl[actuators],target,reference,kp,
                    self.mj_data.qfrc_bias[self.qvel_adr[indices]],self.tau_limit[indices],elapsed,duration)
                self.hit_motor_ticks+=1;self.hit_error=''
            except (ValueError,TypeError,OverflowError) as exc:
                self.hit_playback.cancel();self.hit_error=str(exc)

        def _apply_elastic_band(self):
            now=time.monotonic()
            if not sm_meta and now>=self.next_feedback:
                self.next_feedback=now+.05
                self.feedback.submit(dict(time=now,root=self.mj_data.qpos[:7].tolist(),
                    feet=self.mj_data.xpos[self.foot_ids].tolist(),
                    **(dict(sim_time=float(self.mj_data.time)) if options.terrain_reference_adapted else {})))
                if options.record_motion:self.motion_trace.append((now,self.mj_data.qpos.copy(),self.support_released))
            if now>=self.next_state_read:
                self.next_state_read=now+.02
                if options.operator_state.exists():
                    self.support_state=json.loads(options.operator_state.read_text())
            state=self.support_state
            blend_done=state.get('phase')==3 and state.get('first_output_at',-1)>=0 and now-state['first_output_at']>=2.
            if (state.get('phase')==4 or blend_done) and not self.support_released:
                self.mj_data.eq_active[self.support_eq]=False
                for name,value in original_gravcomp.items():
                    if name:self.mj_model.body_gravcomp[self.mj_model.body(name).id]=value
                self.support_released=True
                print('[sim] PD blend complete: virtual support released; checking free-physics stability',flush=True)
            if self.support_released:return
            start=state.get('first_output_at',-1.)
            if state.get('phase')==3 and start>=0:
                fraction=float(np.clip((now-start)/2.,0.,1.))
                a=fraction*fraction*(3-2*fraction)
                target=np.asarray(state['root'],dtype=np.float64).copy()
                # Virtual support must never pull toward the stored asset yaw.
                start_yaw=Rotation.from_quat(self.support_start[[4,5,6,3]]).as_euler('xyz')[2]
                target_yaw=Rotation.from_quat(target[[4,5,6,3]]).as_euler('xyz')[2]
                target[3:7]=(Rotation.from_euler('z',start_yaw-target_yaw)*
                             Rotation.from_quat(target[[4,5,6,3]])).as_quat()[[3,0,1,2]]
                self.mj_data.mocap_pos[self.support_id]=(1-a)*self.support_start[:3]+a*target[:3]
                self.mj_data.mocap_pos[self.support_id,2]+=.06*np.sin(np.pi*fraction)**2
                rotations=Rotation.from_quat(np.array([self.support_start,target])[:,[4,5,6,3]])
                self.mj_data.mocap_quat[self.support_id]=Slerp([0.,1.],rotations)([a]).as_quat()[0,[3,0,1,2]]

        def _publish_supermimic_feedback(self):
            measured=contact_feedback(self)
            self.feedback.submit(dict(time=time.monotonic(),root=self.mj_data.qpos[:7].tolist(),
                feet=self.mj_data.xpos[self.foot_ids].tolist(),**measured))

    bridge.X2MujocoRosBridge=SupportedBridge
    sys.argv=[sys.argv[0],*rest,'--mjcf',str(compiled),'--no-elastic-band']
    bridge.main()

if __name__=='__main__':main()
