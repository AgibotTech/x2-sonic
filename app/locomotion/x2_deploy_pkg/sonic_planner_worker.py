"""One resident G1 planning process, one outstanding request, complete results.

Queue deserialization runs on a receiver thread, never on the simulation tick.
Only numeric references/diagnostics cross the boundary; ONNX, MuJoCo and IK
objects remain in the child. This module never imports ROS or publishes actions.
"""
from collections import deque
from concurrent.futures import Future
from contextlib import nullcontext
from copy import deepcopy
import math
import multiprocessing as mp
import os
import queue
import signal
import threading
import time
from types import SimpleNamespace


def _unexpected_exit_message(exitcode):
    """Decode multiprocessing's negative signal code without guessing its cause."""
    message = f'Planner process exited unexpectedly: {exitcode}'
    if isinstance(exitcode, int) and exitcode < 0:
        number = -exitcode
        try:
            name = signal.Signals(number).name
        except ValueError:
            name = f'signal {number}'
        message += f' ({name})'
        if number == getattr(signal, 'SIGXCPU', None):
            message += ('; possible RLIMIT_RTTIME or RLIMIT_CPU limit; '
                        'SIGXCPU alone does not establish the cause')
    return message


def _reference_packet(reference):
    result = dict(qpos=reference.qpos.copy(), start=reference.start,
                next_update=reference.next_update,
                heading={key: getattr(reference.heading, key)
                         for key in ('yaw', 'time', 'previous_rate')},
                updates=list(reference.updates),
                constraints=list(reference.constraint_reports))
    speed_scale = getattr(reference, 'arm_reference_speed_scale', None)
    if speed_scale is not None:
        result['arm_reference_speed_scale'] = speed_scale.copy()
    return result


def _planner_main(requests, responses):
    pipeline = reference = profiler = scheduler = blocked_builder = stumble_builder = None
    while True:
        request = requests.get()
        if request is None:
            return
        identifier, operation, values = request
        started = time.monotonic()
        stage_timing = None
        plan_scheduling = None
        scheduling_attempted = False
        previous_scheduling = None
        try:
            if operation == 'initialize':
                from sonic_planner_cpu import PlannerComputeScheduler
                options = values.get('options', {})
                if options.get('simulation_stealth_alternate_arms') and options.get('simulation_stealth_single_arm'):
                    raise ValueError('Choose alternating or single stealth arm styling')
                if (options.get('simulation_stealth_waist_pitch_deg') is not None
                        and not options.get('simulation_stealth_alternate_arms')):
                    raise ValueError('Stealth waist pitch requires alternating stealth arms')
                scheduler = PlannerComputeScheduler(
                    options.get('g1_planner_cpus'), options.get('g1_planner_rt_priority', 0))
                from sonic_deploy_planner import G1DeployPipeline
                if options.get('supermimic_bundle'):
                    from supermimic_reference import make_pipeline
                    pipeline = make_pipeline(**values)
                else:
                    pipeline = G1DeployPipeline(**values)
                if options.get('simulation_w3_mode1_legs'):
                    if options.get('supermimic_bundle'):
                        raise ValueError('W3 mode1 legs require the original SONIC simulator')
                    from sonic_authored_forward import configure_mode1_legs
                    configure_mode1_legs(pipeline)
                if options.get('simulation_zombie_leg_mode') in (1,18):
                    from sonic_zombie_walk import configure_pipeline as configure_walk_legs
                    configure_walk_legs(pipeline,leg_mode=options['simulation_zombie_leg_mode'])
                if options.get('simulation_zombie_left_arm_relaxed'):
                    if options.get('supermimic_bundle'):
                        raise ValueError('Relaxed zombie left arm requires the original SONIC simulator')
                    from sonic_zombie_arms import configure_pipeline as configure_zombie_arms
                    configure_zombie_arms(pipeline)
                if options.get('simulation_zombie_stance'):
                    from sonic_zombie_stance import configure_pipeline
                    configure_pipeline(pipeline, **options['simulation_zombie_stance'])
                if options.get('simulation_zombie_torso_level'):
                    from sonic_zombie_torso import configure_pipeline as configure_torso
                    configure_torso(pipeline)
                if options.get('simulation_stealth_alternate_arms') or options.get('simulation_stealth_single_arm'):
                    if options.get('supermimic_bundle'):
                        raise ValueError('Stealth arm styling requires the original SONIC simulator')
                    from sonic_stealth_arms import configure_pipeline as configure_stealth_arms
                    configure_stealth_arms(pipeline,held_arm=options.get('simulation_stealth_single_arm'),
                        waist_pitch_deg=options.get('simulation_stealth_waist_pitch_deg'))
                if (options.get('simulation_stealth_pelvis_lift_m')
                        or options.get('simulation_stealth_pelvis_pitch_deg') is not None):
                    if options.get('supermimic_bundle'):
                        raise ValueError('Stealth pelvis styling requires the original SONIC reference')
                    from sonic_stealth_stance import configure_pipeline as configure_stealth_stance
                    configure_stealth_stance(pipeline,
                        lift_m=options.get('simulation_stealth_pelvis_lift_m',0.),
                        pitch_deg=options.get('simulation_stealth_pelvis_pitch_deg'))
                if options.get('simulation_step_rhythm'):
                    if options.get('supermimic_bundle'):
                        raise ValueError('Step rhythm requires the original SONIC simulator')
                    from sonic_step_rhythm import configure_pipeline as configure_step_rhythm
                    configure_step_rhythm(pipeline,**options['simulation_step_rhythm'])
                if options.get('enable_blocked_step'):
                    from blocked_step import BlockedStepBuilder
                    from pathlib import Path
                    blocked_builder=BlockedStepBuilder(Path(__file__).resolve().parents[1]/
                        'gear_sonic/data/assets/robot_description/mjcf/x2_ultra.xml',pipeline.processor)
                if options.get('enable_stumble') or options.get('enable_hit'):
                    from simulation_hit import HitReactionBuilder
                    stumble_builder=HitReactionBuilder(pipeline.processor)
                scheduler.bind_threads(pipeline.planner)
                result = dict(metadata=dict(pipeline.metadata, worker_pid=os.getpid(),
                    retarget_native_backend=getattr(
                        getattr(getattr(pipeline.planner, 'engine', None), '_native_solver', None),
                        'metadata', None),
                    planner_scheduler=scheduler.description(),
                    worker_cpu_affinity=(sorted(os.sched_getaffinity(0))
                                         if hasattr(os, 'sched_getaffinity') else None)))
            elif operation == 'enable_stage_profiling':
                if profiler is None:
                    from sonic_planner_stages import PipelineStageProfiler
                    profiler = PipelineStageProfiler(
                        pipeline, scheduling_probe=values.get('scheduling_probe', 'light'))
                result = dict(stage_profiling=True, scheduling_environment=profiler.environment)
            else:
                pipeline.planner.calls.clear()
                pipeline.planner.retargets.clear()
                if operation == 'prepare':
                    reference = pipeline.reference(**values)
                    result = _reference_packet(reference)
                elif operation == 'warmup':
                    result = dict(qpos=pipeline.warmup(**values))
                elif operation == 'blocked_step':
                    if blocked_builder is None:raise RuntimeError('Blocked step is not enabled')
                    clip=blocked_builder.build_reverse_step(values['anchor'],values['previous'],values['history'])
                    result=dict(qpos=clip.pop('qpos'),start=values['boundary'],
                                next_update=values['boundary']+.54,one_shot=clip)
                elif operation == 'plan':
                    boundary, command = values['boundary'], values['command']
                    previous_scheduling = getattr(scheduler, '_last_plan', None)
                    scheduling_attempted = True
                    with scheduler.active() as plan_scheduling, (
                            profiler.capture(boundary) if profiler else nullcontext()) as stage_timing:
                        if abs(reference.start - values['source_start']) > 1e-8:
                            raise RuntimeError('Planner source boundary mismatch')
                        reference.updates.clear()
                        reference.constraint_reports.clear()
                        reference.heading.yaw = values['heading']
                        reference.heading.time = boundary
                        reference.heading.previous_rate = command.yaw_rate
                        stumble_event=values.get('stumble_event')
                        if stumble_event is not None:
                            if stumble_builder is None:raise RuntimeError('Hit reference is not enabled')
                            index=round((boundary-reference.start)*50)
                            previous_pose=reference.qpos[index-1].copy()
                            history=reference.qpos[index-15:index+1].copy()
                        reference.update(boundary, command)
                        stumble=None
                        if stumble_event is not None:
                            stumble=stumble_builder.build(reference.qpos,previous_pose,history,
                                strength=options.get('hit_strength',1.4))
                            reference.qpos=stumble.pop('qpos')
                            stumble['event_id']=stumble_event
                            if options.get('enable_hit'):
                                stumble['scope']='ROS pose reference; external Tracker/MC owns control'
                        result = _reference_packet(reference)
                        if stumble is not None:
                            result['stumble']=stumble
                else:
                    raise ValueError('Unknown planner operation: ' + operation)
                result.update(calls=list(pipeline.planner.calls),
                              retargets=list(pipeline.planner.retargets))
            finished = time.monotonic()
            result.update(compute_seconds=finished-started,
                          worker_started_at=started, worker_finished_at=finished)
            if plan_scheduling is not None:
                result['planner_scheduler'] = plan_scheduling
            if stage_timing is not None:
                stage_timing['predictions'] = list(result.get('calls', []))
                stage_timing['planner_scheduler'] = plan_scheduling
                result['stage_timing'] = stage_timing
            responses.put((identifier, result, None))
        except Exception as exc:
            diagnostics = None
            if operation == 'plan':
                predictions = list(pipeline.planner.calls) if pipeline is not None else []
                finished = time.monotonic()
                diagnostics = dict(calls=predictions, compute_seconds=finished-started,
                                   worker_started_at=started, worker_finished_at=finished)
                if plan_scheduling is None and scheduling_attempted and scheduler is not None:
                    # __enter__ can fail before yielding, but its cleanup may
                    # already have recorded promotion/restoration evidence.
                    # A precheck can fail without updating _last_plan: never
                    # attach that previous request's evidence to this failure.
                    latest_scheduling = getattr(scheduler, '_last_plan', None)
                    if latest_scheduling is not None and latest_scheduling is not previous_scheduling:
                        try:
                            plan_scheduling = scheduler.description().get('last_plan')
                        except Exception as diagnostic_error:
                            diagnostics['planner_scheduler_error'] = (
                                f'{type(diagnostic_error).__name__}: {diagnostic_error}')
                if plan_scheduling is not None:
                    diagnostics['planner_scheduler'] = plan_scheduling
                if stage_timing is not None:
                    stage_timing['predictions'] = predictions
                    stage_timing['planner_scheduler'] = plan_scheduling
                    diagnostics['stage_timing'] = stage_timing
            responses.put((identifier, diagnostics, f'{type(exc).__name__}: {exc}'))
            if scheduler is not None and scheduler.failed:
                return  # Never keep a child with failed RT restoration alive.


class PlannerWorker:
    """Bounded asynchronous RPC; submit/poll never wait for IK or a pipe read."""
    def __init__(self, target=_planner_main):
        ctx = mp.get_context('spawn')
        self.requests, self.responses = ctx.Queue(maxsize=1), ctx.Queue(maxsize=1)
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._closing = threading.Event()
        self._sequence, self._future = 0, None
        self._pending_request = None
        self._stage_cycles = deque(maxlen=256)
        # Keep near-deadline evidence even after the ordinary ring rolls over.
        # These are diagnostics only: admission/deadline/recovery stay unchanged.
        self._slow_stage_cycles = deque(maxlen=32)
        self._slow_stage_count = 0
        self._active_mode_counts = {str(mode): 0 for mode in (0, 1, 2, 3)}
        self._active_prediction_calls = deque(maxlen=256)
        self.process = ctx.Process(target=target, args=(self.requests, self.responses),
                                   name='sonic_g1_planner', daemon=True)
        self.process.start()
        self.receiver = threading.Thread(target=self._receive, name='sonic_plan_receiver', daemon=True)
        self.receiver.start()

    @property
    def busy(self):
        with self._lock:
            return self._future is not None and not self._future.done()

    def _fail(self, message):
        with self._lock:
            if self._future is not None and not self._future.done():
                self._future.set_exception(RuntimeError(message))

    def check(self):
        if self._closing.is_set() or self._closed.is_set():
            raise RuntimeError('Planner worker is closed')
        if not self.process.is_alive():
            message = _unexpected_exit_message(self.process.exitcode)
            self._fail(message)
            raise RuntimeError(message)

    def submit(self, operation, **values):
        self.check()
        with self._lock:
            if self._future is not None and not self._future.done():
                raise RuntimeError('Planner already has an outstanding request')
            self._sequence += 1
            future = self._future = Future()
            self._pending_request = dict(operation=operation, boundary=values.get('boundary'),
                                         submitted_at=time.monotonic())
            # put_nowait hands serialization to the queue's feeder thread.
            # Callers pass immutable commands and detached preparation arrays.
            try:
                self.requests.put_nowait((self._sequence, operation, values))
            except queue.Full as exc:
                self._pending_request = None
                future.set_exception(RuntimeError('Planner request queue is full'))
                raise RuntimeError('Planner request queue is full') from exc
            return future

    def _receive(self):
        while not self._closed.is_set():
            try:
                identifier, result, error = self.responses.get(timeout=.05)
            except queue.Empty:
                if not self.process.is_alive():
                    self._fail('Planner worker closed' if self._closing.is_set() else
                               _unexpected_exit_message(self.process.exitcode))
                    return
                continue
            except (OSError, EOFError, ValueError) as exc:
                self._fail(f'Planner response transport failed: {exc}')
                return
            # Receipt time includes complete transfer and deserialization.
            if result is not None:
                result['received_at'] = time.monotonic()
            with self._lock:
                future = self._future
                if identifier != self._sequence:
                    if future is not None and not future.done():
                        future.set_exception(RuntimeError('Planner response sequence mismatch'))
                    continue
                is_plan = (self._pending_request is not None and
                           self._pending_request['operation'] == 'plan')
                if result is not None and self._pending_request is not None:
                    result['submitted_at'] = self._pending_request['submitted_at']
                self._pending_request = None
                if result is not None and is_plan:
                    for row in result.get('calls', []):
                        mode = str(row.get('mode'))
                        if mode in self._active_mode_counts:
                            self._active_mode_counts[mode] += 1
                        self._active_prediction_calls.append(deepcopy(row))
                stage_record = None
                if result is not None and result.get('stage_timing') is not None:
                    stage_record = dict(deepcopy(result['stage_timing']))
                    stage_record.update({key: result[key] for key in (
                        'submitted_at', 'worker_started_at', 'worker_finished_at', 'received_at')
                        if key in result})
                    self._stage_cycles.append(stage_record)
                if future is not None and not future.done():
                    # Includes diagnostics/counter work and lock waiting before
                    # signaling the Future. The parent's actual resume is later.
                    if result is not None:
                        result['future_ready_at'] = time.monotonic()
                        if stage_record is not None:
                            stage_record['future_ready_at'] = result['future_ready_at']
                            if result['future_ready_at']-result['submitted_at'] >= .50:
                                self._slow_stage_cycles.append(stage_record)
                                self._slow_stage_count += 1
                    if error:
                        future.set_exception(RuntimeError('Planner worker: ' + error))
                    else:
                        future.set_result(result)

    def stage_diagnostics(self):
        with self._lock:
            pending = deepcopy(self._pending_request)
            if pending is not None and pending['operation'] == 'plan':
                pending['elapsed_seconds'] = time.monotonic() - pending['submitted_at']
                pending['incomplete'] = True
                pending['worker_exited'] = self.process.exitcode is not None
            else:
                pending = None
            return dict(cycles=deepcopy(list(self._stage_cycles)), in_progress=pending,
                        slow_cycles=deepcopy(list(self._slow_stage_cycles)),
                        slow_cycle_count=self._slow_stage_count,
                        slow_cycle_threshold_seconds=.50, slow_cycle_capacity=32,
                        active_mode_counts=dict(self._active_mode_counts),
                        active_prediction_calls=deepcopy(list(self._active_prediction_calls)),
                        scope='active_replans_only; stage wall/thread-CPU measured in planner child, '
                              'excluding IPC; thread CPU excludes ONNX worker CPU; '
                              'delivery timestamps use the shared monotonic clock')

    def close(self, grace_seconds=.3):
        if not math.isfinite(grace_seconds) or grace_seconds < 0.:
            raise ValueError('Planner shutdown grace must be finite and nonnegative')
        if self._closing.is_set():
            return
        self._closing.set()
        try:
            self.requests.put_nowait(None)
        except queue.Full:
            pass
        # Keep the receiver alive while a stopped runtime allows an in-flight
        # result to finish. It retains child timing even for a failed Future.
        self.process.join(timeout=grace_seconds)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=.5)
        if self.process.is_alive():
            self.process.kill()
            self.process.join(timeout=.5)
        self.receiver.join(timeout=.1)
        self._closed.set()
        self._fail('Planner worker closed')
        self.receiver.join(timeout=.1)
        for channel in (self.requests, self.responses):
            channel.cancel_join_thread()
            channel.close()


class RemoteReference:
    """Committed numeric reference; the parent has no solver state to pickle."""
    def __init__(self, result):
        self.updates, self.constraint_reports = [], []
        self.install(result)

    def install(self, result):
        self.qpos = result['qpos']
        self.qpos.flags.writeable = False
        self.start, self.next_update = result['start'], result['next_update']
        self.heading = SimpleNamespace(**result['heading'])
        self.updates.extend(result['updates'])
        self.constraint_reports.extend(result['constraints'])
        self._sampler = None

    def window(self, now):
        import numpy as np
        from sonic_x2_planner import ReferenceSampler
        if self._sampler is None:
            self._sampler = ReferenceSampler(self.qpos, fps=50.)
        return self._sampler.sample(now-self.start + np.arange(46)*.02)


class ProcessG1Pipeline:
    reference_fps, replan_seconds, check_budget_seconds = 50., .54, .40
    lead_seconds = replan_seconds

    def __init__(self, model, seed, tracker_bounds, options):
        self.worker = PlannerWorker()
        self.planner = SimpleNamespace(calls=[], retargets=[])
        try:
            result = self.worker.submit('initialize', model=model, seed=seed,
                tracker_bounds=tracker_bounds.copy(), options=dict(options)).result(timeout=60.)
            self.metadata = dict(result['metadata'], scheduling='process_prefetch',
                                 worker_pid=self.worker.process.pid)
        except BaseException:
            self.worker.close()
            raise

    def record(self, result):
        self.planner.calls.extend(result['calls'])
        self.planner.retargets.extend(result['retargets'])
        if result.get('planner_scheduler') is not None:
            self.metadata['planner_scheduler']['last_plan'] = deepcopy(result['planner_scheduler'])

    def reference(self, context, command):
        result = self.worker.submit('prepare', context=context.copy(), command=command).result(timeout=30.)
        self.record(result)
        return RemoteReference(result)

    def warmup(self, context, command):
        result = self.worker.submit('warmup', context=context.copy(), command=command).result(timeout=30.)
        self.record(result)
        return result['qpos']

    def submit_plan(self, reference, boundary, command, heading):
        return self.worker.submit('plan', source_start=reference.start, boundary=boundary,
                                  command=command, heading=heading)

    def enable_stage_profiling(self, scheduling_probe='light'):
        return self.worker.submit('enable_stage_profiling',
                                  scheduling_probe=scheduling_probe).result(timeout=10.)

    def stage_diagnostics(self):
        return self.worker.stage_diagnostics()

    def close(self, grace_seconds=.3):
        self.worker.close(grace_seconds=grace_seconds)
