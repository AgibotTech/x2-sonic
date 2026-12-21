#!/usr/bin/env python3
"""One-shot preparation data extraction; no network or robot control."""
from pathlib import Path
import argparse,json,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'tools'),str(ROOT/'x2_deploy_pkg')]
import numpy as np
import mujoco
from sonic_x2_policy import MUJOCO_JOINT_NAMES
from zero_speed_reference import load_zero_pose,preparation_profile


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--profile',action='store_true');args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    model=mujoco.MjModel.from_xml_path(str(ROOT/'gear_sonic/data/assets/robot_description/mjcf/x2_ultra.xml'))
    bounds=np.array([model.joint(n).range for n in MUJOCO_JOINT_NAMES])
    if [model.joint(n).qposadr[0] for n in MUJOCO_JOINT_NAMES]!=list(range(7,38)):
        raise RuntimeError('Tracker joint layout mismatch')
    pose,metadata=load_zero_pose(model)
    profile=preparation_profile(pose,model) if args.profile else None
    np.savez(args.output/'preparation.npz',bounds=bounds,zero_pose=pose,joint_names=MUJOCO_JOINT_NAMES)
    (args.output/'preparation.json').write_text(json.dumps(dict(zero_reference=metadata,operator_profile=profile),indent=2)+'\n')
    # Exit releases all MuJoCo buffers and native allocation caches before G1.


if __name__=='__main__':main()
