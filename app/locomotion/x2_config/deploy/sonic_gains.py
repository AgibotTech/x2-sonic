"""Effective X2 SONIC deployment PD gains, independent of policy ACTION_SCALE.

The base matches the public X2 author's shipped v16ft8_45000 configuration:
vendor_20260823 plant plus trained_gains_s0_inc_waistmc.yaml at commit
29066c7ca41126ad5299f0515fbb01d9f982bb65, with tuned waist pitch/roll defaults.
These are deployment gains
for that checkpoint, not the training gains of our frozen G1-core v2 tracker.
The previous v2 MuJoCo parity gains remain available for comparisons.
"""
import math


# Effective sonic HANDOFF/ACTIVE waist PD; preparation/damping are separate.
WAIST_PITCH_PD = (28.0592988368, 7.510036354429)
WAIST_ROLL_PD = (22.0, 4.3386113027)


# The author's policy_parameters.hpp gives the vendor_20260823 training base
# gains rounded to eight decimal places. The deployed preset multiplies these
# bare values; it does not apply the old ankle KP x1.5 multiplier.
_PF90 = (114.80248830, 7.30855340)
_PF70 = (34.89892116, 2.22173432)
_PF52 = (12.36855665, 0.78740677)
_WRIST_HEAD_ESTIMATE = (16.77832748, 1.06814150)
_AUTHOR_BASE_PD = {
    "hip_pitch_joint": _PF90,
    "hip_roll_joint": _PF90,
    "hip_yaw_joint": _PF90,
    "knee_joint": _PF90,
    "ankle_pitch_joint": _PF70,
    "ankle_roll_joint": _PF52,
    "waist_yaw_joint": _PF90,
    "waist_pitch_joint": _PF52,
    "waist_roll_joint": _PF52,
    "shoulder_pitch_joint": _PF70,
    "shoulder_roll_joint": _PF70,
    "shoulder_yaw_joint": _PF52,
    "elbow_joint": _PF52,
    "wrist_yaw_joint": _PF52,
    "wrist_pitch_joint": _WRIST_HEAD_ESTIMATE,
    "wrist_roll_joint": _WRIST_HEAD_ESTIMATE,
    "head_yaw_joint": _WRIST_HEAD_ESTIMATE,
    "head_pitch_joint": _WRIST_HEAD_ESTIMATE,
}


def walking_gains(joint_names):
    """Return default effective KP/KD for X2, including the tuned waist PD."""
    kp, kd = {}, {}
    for name in joint_names:
        group = name.split("_", 1)[1] if name.startswith(("left_", "right_")) else name
        if group not in _AUTHOR_BASE_PD:
            raise ValueError(f"Unknown SONIC gain group: {name}")
        base_kp, base_kd = _AUTHOR_BASE_PD[group]
        if group == "waist_pitch_joint":
            base_kp, base_kd = WAIST_PITCH_PD
        elif group == "waist_roll_joint":
            base_kp, base_kd = WAIST_ROLL_PD
        kp[name], kd[name] = base_kp, base_kd
    return kp, kd


def v2_parity_gains(joint_names):
    """Return the previous frozen G1-core v2 MuJoCo deployment profile."""
    armatures = {
        "hip": .025101925, "knee": .025101925,
        "waist_yaw": .010177520, "waist_pitch": .003609725,
        "waist_roll": .003609725, "ankle": .003609725,
        "shoulder": .003609725, "elbow": .003609725,
        "wrist_yaw": .003609725, "wrist_pitch": .00425,
        "wrist_roll": .00425, "head": .00425,
    }
    omega = 10 * 2 * math.pi
    kp, kd = {}, {}
    for name in joint_names:
        matches = [arm for group, arm in armatures.items() if group in name]
        if len(matches) != 1:
            raise ValueError(f"Unknown/ambiguous SONIC gain group: {name}")
        armature = matches[0]
        kp[name] = armature * omega**2 * (1.5 if "ankle" in name else 1.)
        kd[name] = 2 * 2.0 * armature * omega
    return kp, kd
