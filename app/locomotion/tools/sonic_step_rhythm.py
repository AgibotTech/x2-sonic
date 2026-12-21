"""Left-foot-forward holds with bilateral gait phase for the SONIC simulator.

Only the reference clock pauses. The native G1 context keeps its original
four-frame gait phase, so a pause never asks the model to stop/restart walking.
Foot contacts here are predicted kinematics, not measured support forces.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

from sonic_g1_retarget_x2_planner import (
    BLEND_FRAMES, RAW_FPS, Reference, blend, sample,
)
from sonic_idle_reference import _PoseSampler


REPLAN_SECONDS = .54
CONTROL_FPS = 50.
BRAKE_SECONDS = .32


@dataclass(frozen=True)
class StepRhythm:
    # A refractory interval for geometry detection, not a fixed walking pulse.
    walk_seconds: float = .24
    pause_seconds: float = .54

    def __post_init__(self):
        for value in (self.walk_seconds, self.pause_seconds):
            if isinstance(value, bool) or not math.isfinite(value) or not 0. < value <= 5.4:
                raise ValueError('Step walk/pause durations must be finite in (0, 5.4] seconds')

    @property
    def actual_walk_seconds(self):
        return math.ceil(self.walk_seconds * CONTROL_FPS - 1e-9) / CONTROL_FPS

    @property
    def actual_pause_seconds(self):
        return math.ceil(self.pause_seconds * CONTROL_FPS - 1e-9) / CONTROL_FPS


@dataclass
class Landing:
    side: int
    source: float
    brake_start: float
    landed: float
    hold_end: float
    resume_end: float
    pose: np.ndarray
    evidence: dict
    pause: bool = True

    def source_at(self, times):
        """C2 clock with independent landing and restart ramp durations."""
        t = np.asarray(times, dtype=np.float64)
        if not self.pause:
            return self.source + t - self.landed
        ramp = self.landed - self.brake_start
        resume_ramp = self.resume_end - self.hold_end
        u = np.clip((t - self.brake_start) / ramp, 0., 1.)
        decel = self.source - ramp / 2 + ramp * (u - u**3 + .5*u**4)
        v = np.clip((t - self.hold_end) / resume_ramp, 0., 1.)
        accel = self.source + resume_ramp * (v**3 - .5*v**4)
        return np.where(t < self.brake_start,
            self.source - ramp / 2 + t - self.brake_start,
            np.where(t < self.landed, decel,
                np.where(t <= self.hold_end, self.source,
                    np.where(t < self.resume_end, accel,
                        self.source + resume_ramp / 2 + t - self.resume_end))))

    def report(self):
        return dict(foot=('left', 'right')[self.side], source_seconds=self.source,
            pause=self.pause,
            brake_start=self.brake_start, landed=self.landed,
            hold_end=self.hold_end, resume_end=self.resume_end,
            resume_seconds=self.resume_end-self.hold_end, **self.evidence)


class LandingTimeline:
    """Immutable preview; only its state at the next boundary is committed."""

    def __init__(self, wall, source, events=()):
        self.wall, self.source = float(wall), float(source)
        self.events = tuple(events)

    def sample(self, times):
        times = np.asarray(times, dtype=np.float64)
        if not np.isfinite(times).all() or np.any(times < self.wall - 1e-8):
            raise ValueError('Landing clock requires finite monotonic wall times')
        result = self.source + times - self.wall
        for event in self.events:
            result = np.where(times >= event.brake_start, event.source_at(times), result)
        return result

    def active(self, now):
        return next((event for event in self.events
                     if event.pause and event.brake_start <= now < event.resume_end), None)

    def phase(self, now):
        event = self.active(now)
        if event is None:
            return 'walk'
        if now < event.landed:
            return 'landing'
        return 'hold' if now < event.hold_end else 'resume'


class WalkingClock:
    """Advance one gesture half-cycle per step, using the leg source clock.

    Phase is measured in steps. At each predicted landing it reaches the next
    integer, and stays there throughout the hold. The source clock's braking
    and restart ramps also ease the gesture. Replans inherit committed phase;
    previewing future landings never commits their progress.

    Arm phase has a persistent half-cycle offset chosen from the first known
    landing: left foot pairs with right arm, and right foot with left arm.
    """

    def __init__(self, timeline, elapsed=0., *, arm_phase_offset=None):
        self.timeline, self.elapsed = timeline, float(elapsed)
        if not math.isfinite(self.elapsed) or self.elapsed < 0.:
            raise ValueError('Walking gesture phase must be finite and nonnegative')
        if arm_phase_offset not in (None, 0., 1.):
            raise ValueError('Arm phase offset must be zero or one half-cycle')
        self.arm_phase_offset = arm_phase_offset
        self.sources = [timeline.source]
        self.phases = [self.elapsed]
        next_phase = math.floor(self.elapsed + 1e-9) + 1
        for event in timeline.events:
            if event.source <= self.sources[-1] + 1e-9:
                continue
            if self.arm_phase_offset is None:
                # raise_weights has right arm high at even phases and left
                # arm high at odd phases. Landing side 0=left, 1=right.
                self.arm_phase_offset = float((event.side-next_phase) % 2)
            self.sources.append(event.source)
            self.phases.append(float(next_phase))
            next_phase += 1

    def sample(self, times):
        # Stop at the last known landing if the preview has no further step.
        # A later replan extends the mapping from its committed current phase.
        return np.interp(self.timeline.sample(times), self.sources, self.phases)

    def arm_sample(self, times):
        """Return the contralateral arm/torso phase without resetting the clock."""
        return self.sample(times) + (self.arm_phase_offset or 0.)


def landing_candidates(robot, qpos, direction, fps=CONTROL_FPS):
    """Find bilateral step landmarks with the original near-floor guard.

    Zombie walking often shuffles with only millimetres of lift. Requiring a
    large airborne clearance misses those steps, so use fore/aft excursion
    plus collision-sole heights. Keep both sides for arm phase; only a left
    landmark with the left foot ahead may become a pause.
    """
    fk = robot.sample(qpos)
    feet = np.asarray(fk['feet'])
    clearance = np.asarray(fk['clearance'])
    direction = np.asarray(direction, dtype=np.float64)[:2]
    direction /= max(float(np.linalg.norm(direction)), 1e-9)
    relative = np.einsum('nsi,i->ns', feet[:, :, :2] - qpos[:, None, :2], direction)
    rows = []
    for side in range(2):
        peaks, props = find_peaks(relative[:, side], prominence=.015,
                                  distance=max(1, round(.24 * fps)))
        for index, prominence in zip(peaks, props['prominences']):
            # Predict a near-floor stance after maximum foot reach.
            for landed in range(index, min(len(qpos) - 1, index + round(.16*fps)) + 1):
                low = clearance[landed]
                if np.all(low >= -.018) and np.all(low <= .014):
                    rows.append(dict(side=side, time=landed / fps,
                        evidence=dict(foot_excursion_m=float(prominence),
                            sole_clearance_m=low.tolist(),
                            left_foot_ahead_m=float(relative[landed,0]-relative[landed,1]),
                            contact_evidence='reference geometry; not measured forces')))
                    break
    return sorted(rows, key=lambda row: row['time'])


def make_timeline(rhythm, now, source, candidates, sampler, previous=None,
                  last_side=None, last_source=-math.inf):
    """Keep an in-progress brake/hold/resume unchanged across replans."""
    events = []
    carry = previous.active(now) if previous is not None else None
    if carry is not None:
        events.append(carry)
        cursor_wall = carry.resume_end
        cursor_source = carry.source + (carry.resume_end-carry.hold_end)/2
        last_side, last_source = carry.side, carry.source
    else:
        cursor_wall, cursor_source = now, source
    for candidate in candidates:
        target = source + candidate['time']
        pause = (candidate['side'] == 0
                 and candidate['evidence'].get('left_foot_ahead_m', 0.) > 0.)
        ramp = BRAKE_SECONDS if pause else 0.
        if (candidate['side'] == last_side
                or target - last_source < rhythm.actual_walk_seconds - 1e-8
                or target - ramp/2 < cursor_source + .02 - 1e-8):
            continue
        brake = cursor_wall + target - ramp/2 - cursor_source
        landed = brake + ramp
        hold_end = landed + (rhythm.actual_pause_seconds if pause else 0.)
        # Right-foot landmarks advance arm phase without slowing the legs.
        resume = ramp
        event = Landing(candidate['side'], target, brake, landed, hold_end,
                        hold_end + resume,
                        sampler.sample(np.array([candidate['time']]))[0], candidate['evidence'], pause=pause)
        events.append(event)
        cursor_wall, cursor_source = event.resume_end, target + resume/2
        last_side, last_source = event.side, target
    return LandingTimeline(now, source, events)


def _smooth(value):
    u = np.clip(value, 0., 1.)
    return u**3 * (10. + u * (-15. + 6.*u))


def apply_landing_poses(desired, times, timeline, sampler, source, anchor=None):
    """Approach/leave an immutable landing pose without a pelvis rotation jump."""
    desired = desired.copy()
    for event in timeline.events:
        if not event.pause:
            continue
        current = sampler.sample(np.array([np.clip(event.source-source, 0., sampler.end)]))[0]
        delta = event.pose-current
        rotation_delta = (Rotation.from_quat(event.pose[[4,5,6,3]])
                          * Rotation.from_quat(current[[4,5,6,3]]).inv()).as_rotvec()
        brake = (times >= event.brake_start) & (times < event.landed)
        resume = (times > event.hold_end) & (times < event.resume_end)
        for mask, amount in ((brake, _smooth((times-event.brake_start)
                                            / (event.landed-event.brake_start))),
                             (resume, 1.-_smooth((times-event.hold_end)
                                                / (event.resume_end-event.hold_end)))):
            if not np.any(mask):
                continue
            correction, turn = delta, rotation_delta
            if mask is resume and times[0] > event.hold_end and anchor is not None:
                # The landing is now in the past of the rolling native buffer.
                # Match the committed current pelvis/legs, then remove that
                # correction over the remaining acceleration interval.
                correction = np.zeros(38)
                correction[:19] = anchor[:19]-desired[0,:19]
                turn = (Rotation.from_quat(anchor[[4,5,6,3]])
                        * Rotation.from_quat(desired[0,[4,5,6,3]]).inv()).as_rotvec()
                amount = amount/max(float(amount[0]), 1e-12)
            weight = amount[mask,None]
            desired[mask,:3] += weight*correction[:3]
            desired[mask,7:] += weight*correction[7:]
            rotated = (Rotation.from_rotvec(weight*turn)
                       * Rotation.from_quat(desired[mask][:,[4,5,6,3]]))
            desired[mask,3:7] = rotated.as_quat()[:,[3,0,1,2]]
        hold = (times >= event.landed-1e-9) & (times <= event.hold_end+1e-9)
        desired[hold] = event.pose
    return desired


def configure_pipeline(pipeline, walk_seconds=.24, pause_seconds=.54):
    """Pause with left foot ahead; keep both step landmarks for arm phase."""
    rhythm = StepRhythm(walk_seconds, pause_seconds)
    base = getattr(pipeline, 'reference_base', Reference)
    robot = pipeline.planner.engine.dst
    arms = getattr(pipeline, 'simulation_stealth_arms', None)
    landed_torso = getattr(arms, 'apply_landed', None)
    from sonic_stealth_arms import CYCLE_SECONDS
    arm_half_cycle = CYCLE_SECONDS / 2

    class StepRhythmReference(base):
        def __init__(self, *args, **kwargs):
            self._step_wall = self._step_source = 0.
            self._step_timeline = None
            self._step_native = None
            self._step_outer_anchor = None
            self._step_outer_incoming = np.zeros(31)
            self._step_native_incoming = np.zeros(31)
            self._step_last_side = None
            self._step_last_source = -math.inf
            self._step_arm_clock = None
            self._step_upper_entry = None
            self._step_upper_source = None
            self.defer_stealth_arms = True
            # A source-clock pause is separate from the normal zero-speed plan.
            kwargs['idle_policy'] = 'generated'
            super().__init__(*args, **kwargs)

        def _motion_intent(self, intent):
            intent = super()._motion_intent(intent)
            self._step_intent = intent
            return intent

        def _process(self, raw, anchor, incoming_velocity, now):
            # This constrained source horizon is never retimed in-place. Its
            # four G1 context frames retain their native walking velocities.
            native = super()._process(raw, anchor, incoming_velocity, self._step_source)
            self._step_native = native
            self._step_native_incoming = np.array(incoming_velocity, copy=True)
            native_report = self.constraint_reports.pop() if self.constraint_reports else {}
            intent = self._step_intent
            active = intent.command.motion_mode in (18, 24) and intent.moving
            sampler = _PoseSampler(native, self.qpos_fps)
            wall = self._step_wall
            previous = self._step_timeline
            if active:
                if previous is not None:
                    for event in previous.events:
                        if event.landed <= wall + 1e-9 and event.source > self._step_last_source:
                            self._step_last_side, self._step_last_source = event.side, event.source
                candidates = landing_candidates(robot, native, intent.movement_direction()[0])
                timeline = make_timeline(rhythm, wall, self._step_source,
                    candidates, sampler, previous, self._step_last_side, self._step_last_source)
            else:
                timeline = LandingTimeline(wall, self._step_source)
                self._step_last_side, self._step_last_source = None, -math.inf
            times = wall + np.arange(len(native)) / self.qpos_fps
            source_clock = timeline.sample(times)
            source_times = source_clock - self._step_source
            desired = sampler.sample(source_times)
            desired = apply_landing_poses(desired, times, timeline, sampler,
                                          self._step_source, self._step_outer_anchor)
            self._step_timeline = timeline
            prior_source = (previous.sample(np.array([wall-1/self.qpos_fps]))[0]
                            if previous is not None else self._step_source-1/self.qpos_fps)
            # Startup catch-up follows the same moving/stopped gate as the
            # legs, so the publisher cannot chase an arm target during a hold.
            self.arm_reference_speed_scale = np.clip(
                np.diff(np.r_[prior_source, source_clock])*self.qpos_fps, 0., 1.)
            if arms is not None and intent.command.motion_mode == 18 and intent.moving:
                previous_arm = self._step_arm_clock
                elapsed = (float(previous_arm.sample(np.array([wall]))[0])
                           if previous_arm is not None else 0.)
                self._step_arm_clock = WalkingClock(timeline, elapsed,
                    arm_phase_offset=(previous_arm.arm_phase_offset if previous_arm is not None else None))
                arm_times = self._step_arm_clock.arm_sample(times)*arm_half_cycle
                if landed_torso is not None:
                    if self._step_upper_entry is None:
                        self._step_upper_entry = (anchor.copy(), self.heading.yaw)
                        self._step_upper_source = self._step_source
                    heading = self.heading.yaw + intent.command.yaw_rate*(times-self.heading.time)
                    desired = landed_torso(desired, arm_times, heading,
                        *self._step_upper_entry, fps=self.qpos_fps,
                        cycle_seconds=CYCLE_SECONDS,
                        entry_elapsed=np.maximum(source_clock-self._step_upper_source, 0.))
                else:
                    desired = arms.apply(desired, arm_times, self.qpos_fps)
            else:
                self._step_arm_clock = None
                self._step_upper_entry = None
                self._step_upper_source = None
            outer_anchor = anchor if self._step_outer_anchor is None else self._step_outer_anchor
            outer_incoming = (incoming_velocity if self._step_outer_anchor is None
                              else self._step_outer_incoming)
            desired[0] = outer_anchor
            result, report = self.postprocessor.process(desired, 1/self.qpos_fps, outer_incoming)
            if not np.array_equal(result[0], outer_anchor) or not np.array_equal(result[:, :7], desired[:, :7]):
                raise ValueError('Step reference lost its committed pose or root trajectory')
            report = dict(native_report, **report, time=wall)
            if active:
                report['step_rhythm'] = dict(method='left-foot-forward source-clock hold; right step passes through',
                    phase=timeline.phase(wall), source_seconds=self._step_source,
                    pause_foot='left',
                    pause_seconds=rhythm.actual_pause_seconds,
                    minimum_step_seconds=rhythm.actual_walk_seconds,
                    planner_mode=intent.mode, requested_velocity=dict(
                        vx=intent.command.vx, vy=intent.command.vy),
                    native_gait_context='unpaused 30 Hz; no zero-speed conditioning',
                    upper_body_clock=('walking source phase; half-cycle per step; frozen during landed holds'
                        if self._step_arm_clock is not None else 'same paused source clock as legs'),
                    torso_heading=('commanded heading plus gait-synced gesture; pelvis yaw compensated'
                        if self._step_upper_entry is not None else 'native torso'),
                    landings=[event.report() for event in timeline.events])
            if self._step_arm_clock is not None:
                key = 'stealth_single_arm' if arms.held_arm else 'stealth_alternating_arms'
                report[key] = dict(pipeline.metadata['simulation_'+key],
                    elapsed_steps=self._step_arm_clock.elapsed,
                    arm_phase_offset_steps=self._step_arm_clock.arm_phase_offset,
                    template_elapsed_seconds=(self._step_arm_clock.elapsed
                        + (self._step_arm_clock.arm_phase_offset or 0.))*arm_half_cycle,
                    clock='walking source phase; one half-cycle per predicted landing; frozen in holds')
            self.constraint_reports.append(report)
            return result

        def update(self, now, command):
            self.heading.advance(now, command)
            if now + 1e-9 < self.next_update:
                return
            index = self._control_index(now)
            outer_anchor = self.qpos[index].copy()
            outer_incoming = (outer_anchor[7:] - self.qpos[index-1, 7:]) * self.qpos_fps
            source = float(self._step_timeline.sample(np.array([now]))[0])
            offset = source - self._step_source
            g1_context = sample(self.g1_qpos, offset + np.arange(4)/RAW_FPS)
            intent, error = self._intent(g1_context, command)
            new_g1 = self.planner.horizon(g1_context, intent)
            old_g1 = sample(self.g1_qpos, offset + np.arange(BLEND_FRAMES+1)/RAW_FPS)
            aligned_g1, new_x2, retarget = self.planner.retarget(blend(old_g1, new_g1))
            new_x2 = self._offset_reference(self._style_reference(new_x2, intent))
            old = _PoseSampler(self._step_native, self.qpos_fps)
            native_anchor = old.sample(np.array([offset]))[0]
            if offset >= 1/self.qpos_fps - 1e-9:
                native_incoming = (native_anchor[7:] - old.sample(
                    np.array([max(0., offset - 1/self.qpos_fps)]))[0, 7:]) * self.qpos_fps
            else:
                native_incoming = self._step_native_incoming.copy()
            old_x2 = old.sample(offset + np.arange(BLEND_FRAMES+1)/RAW_FPS)
            delta = float(np.max(np.abs(new_x2[0, 7:] - old_x2[0, 7:])))
            self._step_outer_anchor, self._step_outer_incoming = outer_anchor, outer_incoming
            self._step_wall, self._step_source = float(now), source
            combined = self._process(blend(old_x2, new_x2), native_anchor, native_incoming, now)
            self.g1_qpos, self.qpos = aligned_g1, combined
            self.start, self.next_update = float(now), float(now + REPLAN_SECONDS)
            self.updates.append(dict(time=float(now), unblended_joint_jump_rad=delta,
                target_yaw_rad=self.heading.yaw, reference_heading_error_rad=error,
                requested_yaw_rate=command.yaw_rate, planner_yaw_rate=command.yaw_rate,
                planner_mode=intent.mode, retarget_seconds=retarget['seconds'],
                retarget_failures=retarget['failures']))

    pipeline.reference_base = StepRhythmReference
    if landed_torso is not None:
        metadata = pipeline.metadata['simulation_stealth_alternating_arms']
        metadata.update(template_cycle_seconds=CYCLE_SECONDS,
            cycle_seconds=None, cycle_steps=2, phase_offset_steps=1,
            arm_leg_coordination='left foot/right arm; right foot/left arm; first landing locks phase',
            period_policy='one half-cycle per predicted landing; two steps per full cycle')
        for field in ('raise_seconds', 'hold_seconds', 'lower_seconds', 'pause_seconds',
                      'phase_offset_seconds'):
            if field in metadata:
                metadata['template_'+field] = metadata.pop(field)
    pipeline.metadata['simulation_step_rhythm'] = dict(enabled=True,
        scope='original SONIC local simulation only; selected mode18/24 translation',
        requested_walk_seconds=walk_seconds, requested_pause_seconds=pause_seconds,
        minimum_step_seconds=rhythm.actual_walk_seconds,
        pause_seconds=rhythm.actual_pause_seconds, resolution_seconds=1/CONTROL_FPS,
        brake_seconds=BRAKE_SECONDS,
        resume_seconds=dict(left=BRAKE_SECONDS, right=BRAKE_SECONDS),
        method='left-foot-forward hold; bilateral gait landmarks retain native G1 phase',
        pause_foot='left', pause_condition='left foot ahead along movement direction',
        upper_body_clock='arm styles follow walking source phase; frozen in landed holds',
        upper_body_ramps='same braking and restart ramps as legs',
        upper_body_cycle_steps=(2 if landed_torso is not None else None),
        arm_leg_coordination=('contralateral; left foot/right arm and right foot/left arm'
                              if landed_torso is not None else None),
        contact_evidence='original near-floor reference geometry; not measured physical contact')
