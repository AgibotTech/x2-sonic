"""Deployment planner selection. G1 models are owned by the compute worker."""
from pathlib import Path
import math

G1_PLANNER_SHA = '39b553e197f62f077975ba38512bc04781a3fc37c2af7c6756e04629f760edea'
# Each X2 candidate is pinned independently. Bundles contain exactly one of
# these files at models/planner.onnx so an existing model is never overwritten
# when a different candidate is deployed to a new directory.
X2_PLANNER_VARIANTS = {
    'current': {
        'source': 'models/kplanner_g1core/x2_planner_frozen_g1core_v1.onnx',
        'sha256': '190055c7dc7503296d72691e254b161922c405e3a65f058429fe7e906017bbe0',
        'mode_input': True,
    },
    'template': {
        'source': 'models/kplanner_g1core/x2_kplanner_template.onnx',
        'sha256': 'e0c95242b806ddcdb28f5b285f80a59ca1c76b5c914023542d967c24129bf960',
        'mode_input': True,
    },
    'velocity': {
        'source': 'models/kplanner_g1core/x2_kplanner_velocity.onnx',
        'sha256': '81a078f89ece5b2c1c77ec14242c1c361d3b2201c7ee1a4b2ce7a4ac693089c7',
        'mode_input': False,
    },
}
G1_RUNTIME_FILES = (
    'tools/sonic_g1_retarget_x2_planner.py', 'tools/sonic_planner_probe.py',
    'tools/sonic_idle_reference.py',
    'tools/x2_retarget.py', 'tools/sonic_reference_constraints.py',
    'tools/sonic_foot_reference.py', 'x2_deploy_pkg/requirements-sonic-g1.txt',
    'x2_deploy_pkg/sonic_planner_worker.py',
    'x2_deploy_pkg/sonic_planner_stages.py',
    'x2_deploy_pkg/sonic_planner_scheduling.py',
    'x2_deploy_pkg/sonic_planner_cpu.py',
    'x2_deploy_pkg/sonic_parent_cpu.py',
    'x2_deploy_pkg/diagnose_sonic_retarget.py',
    'x2_deploy_pkg/diagnose_sonic_planner_onnx.py',
    'tools/x2_retarget_native.py', 'tools/native/x2_retarget_native.h',
    'tools/native/x2_retarget_native.cpp', 'x2_deploy_pkg/build_sonic_retarget_native.py',
    'x2_config/shared/sonic_reference_left_ankle_p002.yaml',
)
G1_ASSETS = dict(g1_xml='assets/unitree_g1/xmls/g1.xml',
                 retarget_x2_xml='x2_urdf/X2_URDF-v1.3.0/x2_ultra.xml',
                 retarget_x2_urdf='x2_urdf/X2_URDF-v1.3.0/x2_ultra_simple_collision.urdf',
                 reference_limits='x2_config/joint_gains.yaml')


def _positive_integer(value):
    result = int(value)
    if result < 1:
        raise ValueError('must be a positive integer')
    return result


def add_motion_mode_argument(parser):
    from sonic_x2_planner import add_motion_mode_argument as add_argument
    add_argument(parser)


def _cpu_selection(value):
    cpus = set()
    for part in value.split(','):
        bounds = part.split('-')
        if len(bounds) not in (1, 2) or not all(item.isdigit() for item in bounds):
            raise ValueError('expected CPU IDs such as 5,6 or 4-6')
        first, last = int(bounds[0]), int(bounds[-1])
        if first > last or last - first > 4096:
            raise ValueError('invalid CPU range')
        cpus.update(range(first, last + 1))
    return sorted(cpus)


def validate_worker_scheduling(args):
    if (args.planner_backend != 'x2'
            and getattr(args, 'x2_onnx_threads', 4) != 4):
        raise ValueError('--x2-onnx-threads only applies to --planner-backend x2')
    if (args.planner_backend != 'x2'
            and getattr(args, 'x2_onnx_provider', 'cpu') != 'cpu'):
        raise ValueError('--x2-onnx-provider only applies to --planner-backend x2')
    cpus = getattr(args, 'g1_planner_cpus', None)
    priority = getattr(args, 'g1_planner_rt_priority', 0)
    if cpus is not None or priority:
        if args.planner_backend != 'g1-retarget' or args.g1_planner_worker != 'process':
            raise ValueError('Planner CPU/RT options require --planner-backend g1-retarget --g1-planner-worker process')
        if not cpus:
            raise ValueError('--g1-planner-rt-priority requires explicit --g1-planner-cpus')
        if args.g1_onnx_threads > len(cpus):
            raise ValueError('--g1-onnx-threads must not exceed the selected Planner CPU count')
    if priority:
        if (getattr(args, 'tracker_backend', 'process') != 'process'
                or getattr(args, 'tracker_cpu', 'none') == 'none'
                or priority >= getattr(args, 'tracker_rt_priority', 0)):
            raise ValueError('Planner RR requires a pinned process Tracker with a higher RT priority')


def add_arguments(parser):
    group = parser.add_argument_group('Planner backend')
    group.add_argument('--planner-backend', choices=('x2', 'g1-retarget'), default='x2')
    group.add_argument('--expect-x2-planner-variant', choices=tuple(X2_PLANNER_VARIANTS),
                       help='require the verified bundle to contain this X2 Planner variant; '
                            'mandatory for candidate X2 --live startup')
    group.add_argument('--x2-onnx-threads', type=_positive_integer, choices=(1, 2, 4), default=4,
                       help='X2 Planner ONNX intra-op threads; default 4 preserves the live configuration')
    group.add_argument('--x2-onnx-provider', choices=('cpu', 'cuda'), default='cpu',
                       help='native X2 Planner only; CUDA requires a GPU-enabled ORT build and '
                            'refuses session fallback to CPU; Tracker remains on CPU')
    group.add_argument('--g1-planner-worker', choices=('thread', 'process'), default='thread',
                       help='live/timing G1 computation: thread in parent, or isolated process; simulation uses --sim-planning')
    group.add_argument('--g1-horizon-policy', choices=('natural', 'minimum'), default='natural',
                       help='natural: original lengths; minimum: experimental single-horizon length mask, changes gait/speed')
    group.add_argument('--g1-idle-policy', choices=('generated', 'hold'), default='generated',
                       help='generated: replan zero-speed motion; hold: finish a checked standing reference and hold it until the command changes')
    group.add_argument('--g1-zombie-arm-profile', choices=('original', 'reach', 'wrist-only'), default='reach',
                       help='zombie mode only: reach keeps the existing full style, wrist-only changes '
                            'left wrist yaw/pitch, original keeps the unmodified retargeted posture; static zero assets unchanged')
    group.add_argument('--g1-zombie-backward-policy', choices=('mode24', 'reach-walk'), default='mode24',
                       help='reach only: mode24 keeps the original gait; reach-walk uses WALK legs '
                            'with a fixed reach arm pose and a 0.18 m/s minimum planner speed during retreat')
    group.add_argument('--g1-zombie-motion-policy', choices=('legacy', 'reach-walk', 'reach-directional-walk'), default='legacy',
                       help='reach-walk: forward/retreat WALK; reach-directional-walk: retreat/lateral WALK, forward mode24; reach arms')
    group.add_argument('--g1-zombie-backward-speed-scale', type=float, default=1.,
                       help='0.5..1.5 planner conditioning scale during reach-walk retreat; actual speed depends on tracking')
    group.add_argument('--g1-zombie-backward-lean-rad', type=float, default=0.,
                       help='extra posterior waist bias during reach-walk retreat only: 0..0.5 rad')
    group.add_argument('--g1-onnx-threads', type=_positive_integer, default=4,
                       help='positive G1 ONNX intra-op thread count; default 4; inter-op remains 1')
    group.add_argument('--g1-planner-cpus', type=_cpu_selection,
                       help='explicit child CPU subset, e.g. 5,6; excludes reserved Tracker CPUs and leaves other CPUs for ROS')
    group.add_argument('--g1-planner-rt-priority', type=int, default=0, choices=range(10), metavar='0..9',
                       help='opt-in RR for Planner/ORT compute threads during replans only; 0 preserves normal scheduling')
    group.add_argument('--g1-xml', type=Path)
    group.add_argument('--retarget-x2-xml', type=Path)
    group.add_argument('--retarget-x2-urdf', type=Path)
    group.add_argument('--reference-limits', type=Path)
    group.add_argument('--retarget-fps', type=int, choices=range(1, 31), default=15)
    group.add_argument('--retarget-max-nfev', type=int, choices=range(1, 101), default=10)
    group.add_argument('--retarget-solver', choices=('trf', 'bounded-gn', 'bounded-gn-native'), default='trf',
                       help='bounded-gn: experimental IK; bounded-gn-native: explicitly prebuilt native IK; trf: existing solver')
    group.add_argument('--retarget-contact', choices=('rolling', 'sole'), default='rolling')
    group.add_argument('--reference-fit', choices=('feet', 'joint'), default='feet')


def resolve_paths(args, root, development=False):
    """Keep default X2 paths intact; G1 bundles contain both pinned planners."""
    if getattr(args, 'mode', 1) == 18 and args.planner_backend != 'g1-retarget':
        raise ValueError('--mode stealth/18 requires --planner-backend g1-retarget')
    if getattr(args, 'mode', 1) == 19 and args.planner_backend != 'g1-retarget':
        raise ValueError('--mode injured/19 requires --planner-backend g1-retarget')
    if getattr(args, 'mode', 1) == 24 and args.planner_backend != 'g1-retarget':
        raise ValueError('--mode zombie/24 requires --planner-backend g1-retarget')
    if getattr(args, 'g1_planner_worker', 'thread') != 'thread' and args.planner_backend != 'g1-retarget':
        raise ValueError('--g1-planner-worker process requires --planner-backend g1-retarget')
    validate_worker_scheduling(args)
    vendor = root/'third_party/sonic_x2_validation'
    if args.planner is None:
        if args.planner_backend == 'g1-retarget':
            args.planner = (root.parent/'models/planner_sonic.onnx'
                            if development else root/'models/g1_planner.onnx')
        else:
            args.planner = (vendor/'models/kplanner_g1core/x2_planner_frozen_g1core_v1.onnx'
                            if development else root/'models/planner.onnx')
    if args.planner_backend == 'g1-retarget':
        defaults = {key: root/relative for key, relative in G1_ASSETS.items()}
        if development:
            from x2_retarget import G1_XML, X2_XML, X2_URDF
            defaults.update(g1_xml=G1_XML, retarget_x2_xml=X2_XML, retarget_x2_urdf=X2_URDF)
        for key, value in defaults.items():
            if getattr(args, key) is None:
                setattr(args, key, value)


def runtime_options(args):
    tracker_options = {}
    if getattr(args, 'tracker_variant', 'current') != 'current':
        tracker_options['tracker_variant'] = args.tracker_variant
    if getattr(args, 'planner_backend', 'x2') == 'x2':
        threads = getattr(args, 'x2_onnx_threads', 4)
        provider = getattr(args, 'x2_onnx_provider', 'cpu')
        seed = getattr(args, 'planner_seed', 1234)
        # Preserve existing injected-runtime/test contracts at the default.
        return {**tracker_options, **({} if threads == 4 else {'x2_onnx_threads': threads}),
                **({} if provider == 'cpu' else {'x2_onnx_provider': provider}),
                **({} if seed == 1234 else {'seed': seed})}
    return dict(**tracker_options, planner_backend='g1-retarget',
        g1_planner_worker=getattr(args, 'g1_planner_worker', 'thread'), retarget_options={
        **{key: getattr(args, key) for key in (*G1_ASSETS, 'retarget_fps',
            'retarget_max_nfev', 'retarget_solver', 'retarget_contact', 'reference_fit',
            'g1_horizon_policy')},
        'g1_idle_policy': getattr(args, 'g1_idle_policy', 'generated'),
        'g1_zombie_arm_profile': getattr(args, 'g1_zombie_arm_profile', 'reach'),
        'g1_zombie_backward_policy': getattr(args, 'g1_zombie_backward_policy', 'mode24'),
        'g1_zombie_motion_policy': getattr(args, 'g1_zombie_motion_policy', 'legacy'),
        'g1_zombie_backward_speed_scale': getattr(args, 'g1_zombie_backward_speed_scale', 1.),
        'g1_zombie_backward_lean_rad': getattr(args, 'g1_zombie_backward_lean_rad', 0.),
        'g1_onnx_threads': getattr(args, 'g1_onnx_threads', 4),
        'g1_planner_cpus': getattr(args, 'g1_planner_cpus', None),
        'g1_planner_rt_priority': getattr(args, 'g1_planner_rt_priority', 0)})


class G1DeployPipeline:
    reference_fps = 50.
    replan_seconds = .54  # 16/30 s rounded up to the committed 50 Hz grid.
    # Compute one boundary ahead; application and stale-reference deadlines stay
    # on the same 50 Hz grid. Commands are snapshotted at submission time.
    lead_seconds = replan_seconds
    check_budget_seconds = .40

    def __init__(self, model, seed, tracker_bounds, options):
        import numpy as np
        from sonic_g1_retarget_x2_planner import Planner
        from sonic_reference_constraints import JointLimitPostprocessor, load_joint_limits
        from sonic_x2_policy import MUJOCO_JOINT_NAMES
        from x2_retarget import Retargeter, Settings
        from threadpoolctl import threadpool_limits
        # Planning runs on a background worker; the C++ Tracker is a
        # separate process. Avoid BLAS oversubscription for tiny IK matrices.
        self.blas_limit = threadpool_limits(limits=1, user_api='blas')
        engine = Retargeter(options['g1_xml'], options['retarget_x2_xml'],
                            options['retarget_x2_urdf'], Settings(
                                max_nfev=options['retarget_max_nfev'],
                                solver=options.get('retarget_solver', 'trf'),
                                contact_model=options['retarget_contact'],
                                native_library_dir=options.get('retarget_native_library_dir')))
        if engine.dst.joint_names != MUJOCO_JOINT_NAMES:
            raise ValueError('Retarget joint order differs from deployment tracker')
        bounds = np.column_stack([np.maximum(engine.dst.limits[:, 0], tracker_bounds[:, 0]),
                                  np.minimum(engine.dst.limits[:, 1], tracker_bounds[:, 1])])
        limits = load_joint_limits(options['reference_limits'], engine.dst.joint_names,
                                   bounds, engine.speed_limits)
        self.processor = JointLimitPostprocessor(limits, preview_solver=engine.reference_preview_solver,
                                                projection_solver=engine.reference_projection_solver)
        if options['reference_fit'] == 'feet':
            from sonic_foot_reference import FootAwarePostprocessor
            self.processor = FootAwarePostprocessor(limits, engine.dst.path,
                preview_solver=engine.reference_preview_solver,
                projection_solver=engine.reference_projection_solver)
        # MuJoCo mesh compilation leaves sizeable temporary heap allocations.
        # Keep the live retarget models; return only unused heap pages before ORT.
        from sonic_init_memory import trim_unused_heap
        trim_unused_heap()
        print('G1 kinematic models ready; loading ONNX ('+options.get('execution_provider','cpu')+')',flush=True)
        self.planner = Planner(Path(model), seed, retarget_fps=options['retarget_fps'],
                               max_nfev=options['retarget_max_nfev'], retargeter=engine,
                               horizon_policy=options.get('g1_horizon_policy', 'natural'),
                               onnx_threads=options.get('g1_onnx_threads', 4),
                               execution_provider=options.get('execution_provider', 'cpu'))
        self.metadata = dict(backend='g1-retarget', onnx_runtime=self.planner.runtime_config, reference_fps=self.reference_fps,
            replan_seconds=self.replan_seconds, lead_seconds=self.lead_seconds,
            reference_limits=limits.as_dict(),
            options={key: str(value) if isinstance(value, Path) else value for key, value in options.items()})

    def reference(self, context, command):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from sonic_g1_retarget_x2_planner import Reference
        from sonic_x2_planner import root_yaw
        # G1 keeps its own 36-D context, aligned to the measured X2 heading.
        q = self.planner.initial_g1_context.copy()
        align = Rotation.from_euler('z', root_yaw(context[0]) - root_yaw(q[0]))
        origin = q[0, :3].copy(); origin[2] = 0.
        anchor = context[0, :3].copy(); anchor[2] = 0.
        q[:, :3] = align.apply(q[:, :3] - origin) + anchor
        q[:, 3:7] = (align * Rotation.from_quat(q[:, [4, 5, 6, 3]])).as_quat()[:, [3, 0, 1, 2]]
        self.planner.initial_g1_context = q

        class GridReference(getattr(self,'reference_base',Reference)):
            def update(self, now, cmd):
                super().update(now, cmd)
                self.next_update = math.ceil((self.next_update - 1e-9) * 50.) / 50.

        result = GridReference(self.planner, context, command, postprocessor=self.processor,
                               reference_offset=self.processor.limits.reference_offset,
                               idle_policy=self.metadata['options'].get('g1_idle_policy', 'generated'),
                               zombie_arm_profile=self.metadata['options'].get('g1_zombie_arm_profile', 'reach'),
                               zombie_backward_policy=self.metadata['options'].get('g1_zombie_backward_policy', 'mode24'),
                               zombie_motion_policy=self.metadata['options'].get('g1_zombie_motion_policy', 'legacy'),
                               zombie_backward_speed_scale=self.metadata['options'].get('g1_zombie_backward_speed_scale', 1.),
                               seed_arms_from_x2_stand=self.metadata['options'].get('simulation_g1_seed_arms_from_stand', False),
                               zombie_backward_lean_rad=self.metadata['options'].get('g1_zombie_backward_lean_rad', 0.))
        result.next_update = self.replan_seconds
        return result

    def warmup(self, context, command):
        # Full IK/fit warmup; speculative plans never replace the live reference.
        return self.reference(context, command).qpos
