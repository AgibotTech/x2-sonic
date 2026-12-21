"""Local simulation ground slope, fixed to the robot's spawn heading."""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def configure_slope(model,data,degrees,*,prepared_qpos=None,fixed_floor_z=None):
    """Slope in degrees: positive uphill, negative downhill along body +X.

    Position the plane against the foot collision spheres for both startup
    and preparation poses. Preserve the robot state and gravity. World-body
    geometry caches need explicit refresh; mj_forward alone does not update
    a plane whose model orientation was changed after compilation.
    """
    import mujoco
    degrees=float(degrees)
    if not math.isfinite(degrees) or abs(degrees)>=90.:
        raise ValueError('Terrain slope must be finite and between -90 and 90 degrees')
    report=dict(enabled=degrees!=0.,slope_degrees=degrees,
        alignment='robot initial pelvis heading; plane fixed after initialization',
        robot_reference_changed=False,gravity_changed=False)
    if degrees==0.:return report
    floor=model.geom('floor').id
    if model.geom_bodyid[floor]!=0 or model.geom_type[floor]!=int(mujoco.mjtGeom.mjGEOM_PLANE):
        raise ValueError('Slope requires the world floor plane')
    feet=[model.body(side+'_ankle_roll_link').id for side in ('left','right')]
    spheres=np.flatnonzero(np.isin(model.geom_bodyid,feet)
        &(model.geom_type==int(mujoco.mjtGeom.mjGEOM_SPHERE))&(model.geom_contype!=0))
    if not len(spheres):raise ValueError('Slope placement needs foot collision spheres')
    saved=data.qpos.copy()
    poses=[saved]
    if prepared_qpos is not None:
        prepared=np.asarray(prepared_qpos,dtype=float)
        if prepared.shape!=saved.shape or not np.isfinite(prepared).all():
            raise ValueError('Invalid terrain preparation pose')
        poses.append(prepared)
    heading=float(Rotation.from_quat(saved[[4,5,6,3]]).as_euler('ZYX')[0])
    rotation=Rotation.from_euler('z',heading)*Rotation.from_euler('y',-degrees,degrees=True)
    normal=rotation.as_matrix()[:,2]
    model.geom_quat[floor]=rotation.as_quat()[[3,0,1,2]]
    model.geom_pos[floor,:2]=saved[:2] if fixed_floor_z is None else 0.
    probe=mujoco.MjData(model)
    # mj_setConst resets its data.qpos: use private scratch data throughout.
    mujoco.mj_setConst(model,probe)
    minimum=math.inf
    for pose in poses:
        probe.qpos[:]=pose
        mujoco.mj_kinematics(model,probe)
        clearances=(probe.geom_xpos[spheres]-model.geom_pos[floor])@normal-model.geom_size[spheres,0]
        minimum=min(minimum,float(clearances.min()))
    clearance=.0002
    if fixed_floor_z is None:
        model.geom_pos[floor,2]+=(minimum-clearance)/normal[2]
    else:
        if not math.isfinite(fixed_floor_z):raise ValueError('Invalid fixed terrain height')
        model.geom_pos[floor,2]=fixed_floor_z
    mujoco.mj_setConst(model,probe)
    data.geom_xpos[floor]=probe.geom_xpos[floor]
    data.geom_xmat[floor]=probe.geom_xmat[floor]
    mujoco.mj_forward(model,data)
    np.testing.assert_array_equal(data.qpos,saved)
    resulting=[]
    for pose in poses:
        probe.qpos[:]=pose
        mujoco.mj_kinematics(model,probe)
        distances=(probe.geom_xpos[spheres]-model.geom_pos[floor])@normal-model.geom_size[spheres,0]
        resulting.append(float(distances.min()))
    if fixed_floor_z is not None and min(resulting)<-.0005:
        raise ValueError('Adapted startup reference penetrates the fixed slope')
    report.update(initial_heading_degrees=math.degrees(heading),
        forward_world_xy=[math.cos(heading),math.sin(heading)],
        plane_normal_world=normal.tolist(),floor_position=model.geom_pos[floor].tolist(),
        floor_quaternion_wxyz=model.geom_quat[floor].tolist(),
        minimum_sole_clearance_by_pose_m=resulting,placement_clearance_m=clearance,
        floor_height_mode='fixed_reference_plane' if fixed_floor_z is not None else 'startup_foot_placement',
        forward_height_change_per_meter=math.tan(math.radians(degrees)))
    return report
