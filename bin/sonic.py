"""Release orchestration. Install/preflight never call robot control."""

import argparse
import datetime
import ipaddress
import json
import os
from pathlib import Path
import platform
import re
import select
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time


ROOT = Path(os.environ["SONIC_RELEASE_ROOT"])
APP = ROOT / "app"
ARCH = platform.machine()
PC2_BACKEND = os.environ.get("SONIC_PC2_BACKEND") or ("gpu" if ARCH == "aarch64" else "cpu")
GPU_RUNTIME = ROOT / '.deps/pc2-gpu-runtime-1.0.1/aarch64'
if ARCH == "aarch64" and PC2_BACKEND not in {"cpu", "gpu"}:
    raise SystemExit("SONIC_PC2_BACKEND 必须为 cpu 或 gpu")
CPU_PC2 = ARCH == "aarch64" and PC2_BACKEND == "cpu"
BUILD = ROOT / ".build" / ("aarch64-cpu" if CPU_PC2 else ARCH)
VENV = ROOT / (".deps/venv-pc2-cpu" if CPU_PC2 else ".venv")
AIM = BUILD / "aimdk_msgs"
WS = BUILD / "ws"
if CPU_PC2:
    ORT = (ROOT / (os.environ.get("SONIC_CPU_ORT_ROOT") or ".deps/onnxruntime-cpu/784dbef93b40196aa668d29d78294a81c0d21361d36530b817bb24d87e8730e8")).resolve()
else:
    ORT = Path(os.environ.get("SONIC_ORT_ROOT", GPU_RUNTIME / 'onnxruntime' if ARCH == 'aarch64' else ROOT / '.deps/onnxruntime')).resolve()
ROS = Path("/opt/ros/humble")
TRACKER = WS / "install/lib/agi_x2_deploy_onnx_ref/x2_deploy_onnx_ref"
PY = str(ROOT / "bin/python")
DUAL = APP / "policies/x2_sonic_v16ft8_45000_dual.onnx"
# Native dual-head mode ignores --model for inference; use the dual graph as bootstrap.
MODEL = DUAL
PLANNER = APP / "planner_stack/models/planner_onnx/x2_planner_template.onnx"
ANCHOR = APP / "planner_stack/models/kplanner_idle_anchor_g1teleop_v3_roll0.pkl"
TUNING = APP / "gear_sonic_deploy/configs/real_deploy_tuning/kp22_baseline.yaml"
from assets import install_assets, sha, verify_assets
from sonic_session_lock import replace_session


def fail(s):
    raise SystemExit("ERROR: " + s)


def caller_path(value):
    if value is None:
        return None
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = Path(os.environ.get("SONIC_CALLER_CWD", str(ROOT))) / path
    return path.resolve()


def prepare_assets(role, models_only=False):
    install_assets(ROOT, role, models_only=models_only)


def config(path=None):
    if path:
        p = Path(path).expanduser()
        # bin/python changes CWD to app; resolve user arguments from caller.
        if not p.is_absolute():
            p = Path(os.environ.get("SONIC_CALLER_CWD", str(ROOT))) / p
    else:
        p = ROOT / "config/robot.env"
    if not p.is_file():
        fail(f"配置缺失：{p}；请填写 config/robot.env")
    data = {}
    allowed = {"ROBOT_NAME", "SOC1_HOST", "SOC1_USER", "SOC0_HOST", "SOC0_EM_PORT", "ROS_DOMAIN_ID"}
    aliases = {
        "PC2_HOST": "SOC1_HOST",
        "PC2_USER": "SOC1_USER",
        "PC1_HOST": "SOC0_HOST",
        "PC1_EM_PORT": "SOC0_EM_PORT",
    }
    for line in p.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        if "=" not in line:
            fail("配置每行必须是 KEY=value")
        k, v = line.split("=", 1)
        k = aliases.get(k, k)
        if k not in allowed:
            fail("未知配置项 " + k)
        v = shlex.split(v, comments=True)
        if len(v) != 1:
            fail("配置值缺失 " + k)
        data[k] = v[0]
    for k in ["ROBOT_NAME", "SOC1_HOST", "SOC1_USER", "SOC0_HOST"]:
        if not data.get(k) or "<" in data[k]:
            fail("请填写 " + k)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", data["ROBOT_NAME"]):
        fail("ROBOT_NAME 格式无效")
    for k in ["SOC0_HOST", "SOC1_HOST"]:
        try:
            ipaddress.ip_address(data[k])
        except ValueError:
            fail(k + " 必须是这台机器人的 IP 地址")
    for k, default in [("SOC0_EM_PORT", "50080"), ("ROS_DOMAIN_ID", "0")]:
        data.setdefault(k, default)
        if not data[k].isdigit():
            fail(k + " 必须是整数")
    if not 0 <= int(data["ROS_DOMAIN_ID"]) <= 232:
        fail("ROS_DOMAIN_ID 范围为 0..232")
    return data


def controller_env(cfg):
    # Adapt the public device names to the controller's environment interface.
    return dict(
        cfg,
        PC2_HOST=cfg["SOC1_HOST"],
        PC2_USER=cfg["SOC1_USER"],
        PC1_HOST=cfg["SOC0_HOST"],
        PC1_EM_PORT=cfg["SOC0_EM_PORT"],
    )


def baseline_env():
    e = json.loads((ROOT / "config/effective_env.json").read_text())
    e.update(
        PC2_PREFIX=str(APP),
        X2_REPO_ROOT=str(APP),
        KPLANNER_PYTHON=PY,
        X2_RITUAL_MODEL=str(DUAL),
        X2_RITUAL_TUNING=str(TUNING),
        X2_TRACKER_ORT_ROOT=str(ORT),
        KPLANNER_TAPE_DIR=str(ROOT / "logs/planner_tapes"),
    )
    e.pop("X2_WB_TOKEN_MODEL", None)
    e.pop("X2_WB_TOKENIZER", None)
    for k in ["PC1_HOST", "PC2_HOST", "PC2_USER", "PC2_AIMDK_PREFIX", "X2_WB_LAPTOP_HOST"]:
        e.pop(k, None)
    return e


def runtime_env(sim=False, cfg=None):
    env = os.environ.copy()
    env.update(baseline_env())
    env["ROS_LOG_DIR"] = str(ROOT / "logs/ros")
    ros = ROS
    aim = AIM
    ros_py = [
        ros / "local/lib/python3.10/dist-packages",
        ros / "lib/python3.10/site-packages",
        aim / "local/lib/python3.10/dist-packages",
        aim / "lib/python3.10/site-packages",
    ]
    env["SONIC_ROS_PYTHONPATH"] = ":".join(map(str, ros_py))
    env["PYTHONPATH"] = (
        str(ros / "lib/python3.10/dist-packages")
        + ":"
        + str(APP)
        + ":"
        + str(APP / "gear_sonic/scripts")
        + ":"
        + env["SONIC_ROS_PYTHONPATH"]
    )
    env["LD_LIBRARY_PATH"] = (
        ":".join(map(str, [ORT / "lib", AIM / "lib", ROS / "lib", WS / "install/lib"]))
        + ":"
        + os.environ.get("LD_LIBRARY_PATH", "")
    )
    if ARCH == 'aarch64' and not CPU_PC2:
        env['PYTHONPATH'] = str(GPU_RUNTIME / 'python') + ':' + env['PYTHONPATH']
        env['LD_LIBRARY_PATH'] += ':/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu:' + str(GPU_RUNTIME / 'lib')
    env["AMENT_PREFIX_PATH"] = os.pathsep.join(map(str, (WS / "install", aim, ros)))
    env["PATH"] = str(ros / "bin") + ":" + os.environ["PATH"]
    env["X2_PLANT"] = "vendor_20260823"
    if sim:
        env.update(
            ROS_LOCALHOST_ONLY="1",
            ROS_DOMAIN_ID="77",
            RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
            X2_TRACKER_ONNX_PROVIDER="cpu",
            X2_TRACKER_CUDA_MODE="standard",
        )
        # Both the C++ and Python planner CPU session use bundled runtimes.
    elif cfg:
        env.update(controller_env(cfg))
        if CPU_PC2:
            env.update(SONIC_PC2_BACKEND="cpu", SONIC_CPU_ORT_ROOT=str(ORT),
                       X2_TRACKER_ONNX_PROVIDER="cpu", X2_TRACKER_CUDA_MODE="standard")
        else:
            env.update(SONIC_PC2_BACKEND="gpu", X2_TRACKER_ONNX_PROVIDER="cuda", X2_TRACKER_CUDA_MODE="graph-high")
        env.update(PC2_AIMDK_PREFIX=str(aim), SONIC_PC2_WS=str(WS),
                   SONIC_PC2_VENV=str(VENV), SONIC_PC2_LAUNCH="1")
        env["ROS_LOCALHOST_ONLY"] = "0"
    return env


def check_hashes():
    manifest = json.loads((ROOT / "MANIFEST.json").read_text())
    role = "operator" if ARCH == "x86_64" else "pc2"
    for relative, entry in manifest["files"].items():
        if role not in entry["roles"]:
            continue
        if CPU_PC2 and relative.startswith("assets/pc2/onnxruntime-gpu/"):
            continue
        path = ROOT / relative
        if path.is_symlink() or not path.is_file() or sha(path) != entry["sha256"]:
            fail("随库文件缺失或校验失败：" + relative)
        if entry["executable"] and not os.access(path, os.X_OK):
            fail("可执行权限缺失：" + relative)
    verify_assets(ROOT, role)


def check_build():
    if not os.access(TRACKER, os.X_OK) or not (WS / "install/setup.bash").is_file():
        fail("找不到本地控制器，请先运行本端的编译脚本：" + str(TRACKER))
    if not (VENV / "bin/python3").is_file():
        fail("缺少本端 Python 环境，请先完成依赖安装")


def preflight(role):
    expected = "aarch64" if role == "pc2" else "x86_64"
    if ARCH != expected:
        fail(f"{role} 需要 {expected}，当前为 {ARCH}")
    check_build()
    check_hashes()
    env = runtime_env(sim=role == "operator", cfg=config() if role == "pc2" else None)
    linked = subprocess.run(["ldd", str(TRACKER)], env=env, check=True, text=True, capture_output=True)
    if "not found" in linked.stdout:
        fail(linked.stdout)
    if role == "operator":
        pico_service_path()
        probe = (
            "from sensor_msgs.msg import Imu; "
            "import aimdk_msgs.msg, onnxruntime, mujoco, xrobotoolkit_sdk; "
            "from gear_sonic.scripts.pico_manager_thread_server import compute_from_body_poses"
        )
    else:
        probe = "from sensor_msgs.msg import Imu; import aimdk_msgs.msg, onnxruntime"
    subprocess.run([PY, "-c", probe], env=env, check=True)
    if role == "pc2":
        probe = ('import onnxruntime as o,numpy as n,sys; '
                 'p=sys.argv[2]; providers=[p] if p=="CPUExecutionProvider" else [p,"CPUExecutionProvider"]; '
                 's=o.InferenceSession(sys.argv[1],providers=providers); '
                 'assert s.get_providers()[0]==p, f"{p} initialization failed"; s.disable_fallback(); '
                 'i=s.get_inputs()[0]; out=s.run(None,{i.name:n.zeros((1,2511),n.float32)}); '
                 'assert all(n.isfinite(v).all() for v in out); '
                 'print(f"实际推理预检通过: {s.get_providers()[0]}, ONNX Runtime {o.__version__}",flush=True)')
        provider = "CPUExecutionProvider" if CPU_PC2 else "CUDAExecutionProvider"
        subprocess.run([PY, "-c", probe, str(DUAL), provider], env=env, check=True)
    print("预检通过。未启动控制。", flush=True)


def port_free(ports):
    # Read-only socket inventory, including owners when the kernel exposes them.
    r = subprocess.run(["ss", "-H", "-tlnp"], capture_output=True, text=True, check=True)
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) > 3 and any(fields[3].endswith(":" + str(p)) for p in ports):
            fail("端口已被其他会话占用：" + line + "；先正常结束占用该端口的会话")


def reclaim_old_pico_stack(commands, *, sim=False):
    """Recover detached reference-only members of the old local Pico stack.

    A live deploy/Tracker needs the old supervisor's MC handoff, not a port
    sweep. Refuse to restart underneath one, including older installations.
    """
    allowed = ('planner', 'watchdog', 'bridge', 'tracker') if sim else ('planner', 'watchdog', 'hand_bridge')
    expected = {name: cmd for name, cmd in commands if name in allowed}
    proc_root = Path('/proc')
    handles = {}
    try:
        for entry in proc_root.iterdir():
            if not entry.name.isdecimal():
                continue
            pid = int(entry.name)
            try:
                if entry.stat().st_uid != os.getuid():
                    continue
                argv = [os.fsdecode(a) for a in (entry / 'cmdline').read_bytes().split(b'\0') if a]
                if not argv:
                    continue
                if not sim and any(Path(a).name in ('deploy_x2.sh', 'start_x2_deploy_ritual.sh', 'x2_deploy_onnx_ref') for a in argv[:2]):
                    fail(f'旧实机控制进程 PID {pid} 仍存在；请先完成其安全退出和 MC 交接')
                if os.getsid(pid) != pid:
                    continue
                stat = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
                parent = int(stat[1])
                if parent != 1 and (proc_root / str(parent) / 'comm').read_text().strip() != 'systemd':
                    continue
                def matches(name, cmd):
                    if argv == cmd or (len(argv) == len(cmd) and argv[1:] == cmd[1:] and cmd[0] == PY):
                        return True
                    # The sim tracker command embeds its own run log path.
                    if sim and name == 'tracker' and '--log-dir' in argv and '--log-dir' in cmd:
                        old = argv.copy()
                        new = cmd.copy()
                        old_log = Path(old[old.index('--log-dir') + 1])
                        if old_log.name != 'tracker' or old_log.parent.parent != ROOT / 'logs' or not old_log.parent.name.startswith('sim_'):
                            return False
                        old[old.index('--log-dir') + 1] = new[new.index('--log-dir') + 1]
                        return old == new
                    return False
                name = next((name for name, cmd in expected.items() if matches(name, cmd)), None)
                if name is None:
                    continue
                fd = os.pidfd_open(pid)
                try:
                    if (entry / 'stat').read_text().rsplit(')', 1)[1].split()[19] == stat[19]:
                        handles[fd] = (pid, name)
                finally:
                    if fd not in handles:
                        os.close(fd)
            except (OSError, IndexError, ValueError):
                continue
        pending = set(handles)
        for sig, timeout in AUX_STOP_STEPS:
            for fd in pending:
                pid, name = handles[fd]
                print(f'回收旧 Pico {name} PID {pid}', flush=True)
                try:
                    signal.pidfd_send_signal(fd, sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + timeout
            while pending and (remaining := deadline - time.monotonic()) > 0:
                ready, _, _ = select.select(list(pending), [], [], remaining)
                pending.difference_update(ready)
            if not pending:
                break
        if pending:
            fail('旧 Pico 辅助进程未退出，未启动新会话')
    finally:
        for fd in handles:
            os.close(fd)


def sim_component_markers():
    return [
        str(APP / "gear_sonic/scripts/pc2_kplanner_onnx.py"),
        str(APP / "gear_sonic_deploy/scripts/x2_pose_watchdog.py"),
        str(APP / "gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py"),
        str(TRACKER),
    ]


def sim_component_processes():
    markers = {Path(p).name for p in sim_component_markers()}
    found = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != os.geteuid():
                continue
            cmdline = (entry / "cmdline").read_bytes()
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        argv = [os.fsdecode(arg) for arg in cmdline.split(b"\0") if arg]
        if any(Path(arg).name in markers for arg in argv[:2]):
            found[int(entry.name)] = cmdline
    return found


def proc_listener_sockets(ports):
    records = []
    for table in ["/proc/net/tcp", "/proc/net/tcp6"]:
        try:
            rows = Path(table).read_text().splitlines()[1:]
        except OSError:
            continue
        for row in rows:
            cols = row.split()
            if len(cols) <= 9 or cols[3] != "0A":
                continue
            try:
                port = int(cols[1].rsplit(":", 1)[1], 16)
            except (IndexError, ValueError):
                continue
            if port in ports:
                records.append((port, cols[1], cols[9]))
    return records


def process_owns_socket(pid, inodes):
    try:
        for fd in Path(f"/proc/{pid}/fd").iterdir():
            try:
                target = os.readlink(fd)
            except OSError:
                continue
            if target.startswith("socket:[") and target[8:-1] in inodes:
                return True
    except OSError:
        pass
    return False


def proc_socket_owners(inodes):
    if not inodes:
        return set()
    owners = set()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            for fd in (entry / "fd").iterdir():
                try:
                    target = os.readlink(fd)
                except OSError:
                    continue
                if target.startswith("socket:[") and target[8:-1] in inodes:
                    owners.add(int(entry.name))
                    break
        except OSError:
            continue
    return owners


def fuser_socket_owners(ports):
    fuser = shutil.which("fuser")
    if not fuser:
        return set()
    owners = set()
    for port in ports:
        r = subprocess.run([fuser, "-n", "tcp", str(port)], capture_output=True, text=True)
        label = re.compile(r"^\s*" + str(port) + r"/tcp\s*:")
        for section in (r.stdout + "\n" + r.stderr).splitlines():
            if not label.match(section):
                continue
            section = section.split(":", 1)[1]
            owners.update(map(int, re.findall(r"\b\d+\b", section)))
    return owners


def fuser_signal_ports(ports, signal_name):
    fuser = shutil.which("fuser")
    if not fuser:
        return False
    for port in ports:
        subprocess.run(
            [fuser, "-k", "-" + signal_name, "-n", "tcp", str(port)], capture_output=True, text=True
        )
    return True


def sim_listeners(ports, identify=True):
    r = subprocess.run(["ss", "-H", "-ltnp"], capture_output=True, text=True)
    lines = []
    owners = set()
    for line in r.stdout.splitlines():
        fields = line.split()
        if len(fields) <= 3 or not any(fields[3].endswith(":" + str(p)) for p in ports):
            continue
        lines.append(line)
        owners.update(map(int, re.findall(r"pid=(\d+)", line)))
    sockets = proc_listener_sockets(ports)
    inodes = {inode for _, _, inode in sockets}
    fuser_owners = set()
    if identify:
        owners.update(proc_socket_owners(inodes))
        fuser_owners = fuser_socket_owners(ports) if lines or sockets else set()
        owners.update(fuser_owners)
    if not lines:
        lines = [f"LISTEN *:{port} inode {inode}" for port, _, inode in sockets]
    return lines, owners, inodes, fuser_owners


def reclaim_sim_ports(ports, retry=0):
    lines, owners, inodes, fuser_owners = sim_listeners(ports)
    components = sim_component_processes()
    if not lines and not components:
        return
    pids = set()
    for pid in set(components) | owners | fuser_owners:
        try:
            uid = Path(f"/proc/{pid}").stat().st_uid
        except (FileNotFoundError, PermissionError):
            continue
        if uid == os.geteuid():
            pids.add(pid)

    # Pin each verified process with pidfd so a recycled PID cannot be signalled.
    handles = {}
    markers = {Path(p).name for p in sim_component_markers()}
    try:
        for pid in sorted(pids):
            if pid == os.getpid():
                continue
            try:
                fd = os.pidfd_open(pid)
            except ProcessLookupError:
                continue
            except OSError as exc:
                fail(f"无法安全管理仿真进程 PID {pid}：{exc}")
            if pid in components:
                try:
                    cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
                except FileNotFoundError:
                    os.close(fd)
                    continue
                except PermissionError:
                    os.close(fd)
                    fail(f"无法核对仿真进程 PID {pid}，未重启")
                argv = [os.fsdecode(arg) for arg in cmdline.split(b"\0") if arg]
                if not any(Path(arg).name in markers for arg in argv[:2]):
                    os.close(fd)
                    fail(f"仿真进程 PID {pid} 身份已变化，未重启")
            elif pid in fuser_owners:
                pass
            elif not process_owns_socket(pid, inodes):
                os.close(fd)
                continue
            handles[fd] = pid

        if handles:
            pids = ", ".join(str(pid) for pid in handles.values())
            print("正在正常结束占用仿真端口的旧进程（PID " + pids + "）…", flush=True)
            for fd in handles:
                try:
                    signal.pidfd_send_signal(fd, signal.SIGINT)
                except ProcessLookupError:
                    pass
            pending = set(handles)
            ready, _, _ = select.select(list(pending), [], [], 8)
            pending.difference_update(ready)
            if pending:
                for fd in pending:
                    try:
                        signal.pidfd_send_signal(fd, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                ready, _, _ = select.select(list(pending), [], [], 3)
                pending.difference_update(ready)
            if pending:
                for fd in pending:
                    try:
                        signal.pidfd_send_signal(fd, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                ready, _, _ = select.select(list(pending), [], [], 2)
                pending.difference_update(ready)
            if pending:
                fail(
                    "仿真旧进程未能退出，未启动新实例；PID "
                    + ", ".join(str(handles[fd]) for fd in pending)
                )
            print("旧仿真进程已退出，继续启动。", flush=True)
    finally:
        for fd in handles:
            os.close(fd)

    lines, _, _, _ = sim_listeners(ports, identify=False)
    if lines:
        if fuser_signal_ports(ports, "TERM"):
            print("仿真端口仍在监听，使用 fuser 请求结束占用进程…", flush=True)
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                lines, _, _, _ = sim_listeners(ports, identify=False)
                if not lines:
                    break
                time.sleep(0.2)
            if lines:
                fuser_signal_ports(ports, "KILL")
                time.sleep(0.2)
                lines, _, _, _ = sim_listeners(ports, identify=False)
        if not lines:
            return
        if retry < 2:
            print("仿真端口仍在监听，重新识别占用进程…", flush=True)
            return reclaim_sim_ports(ports, retry + 1)
        fail("自动结束旧进程后端口仍被占用：" + "；".join(lines) + "；请用 ss -ltnp 查看占用程序")


def tracker_command(log, plan=False):
    if plan:
        return [str(TRACKER), "<运行参数由本地 YAML 生成>"]
    import yaml

    tuning = yaml.safe_load(TUNING.read_text())
    binary = TRACKER
    cmd = [
        str(binary),
        "--model",
        str(MODEL),
        "--dual-model",
        str(DUAL),
        "--whole-body-teleop",
        "--input-type",
        "zmq",
        "--zmq-pose-host",
        "127.0.0.1",
        "--zmq-pose-port",
        "5658",
        "--zmq-debug-port",
        "5657",
        "--smpl-intent-host",
        "127.0.0.1",
        "--smpl-intent-port",
        "5573",
        "--wrist-bypass",
        "ik",
        "--head-bypass",
        "ref",
        "--intra-op-threads",
        "3",
        "--onnx-provider",
        "cpu",
        "--onnx-cuda-mode",
        "standard",
        "--wb-switch-ramp-s",
        "0.4",
        "--disable-pose-ref-watchdog",
        "--autostart-after",
        "5",
        "--log-dir",
        str(log / "tracker"),
        "--timing-seconds",
        "600",
        "--flight-recorder-seconds",
        "60",
    ]
    for k, v in tuning.items():
        if k == "description":
            continue
        if k == "max_target_dev_head":
            v = 0.40  # tested head-ref bypass wrapper
        cmd += ["--" + k.replace("_", "-"), str(v)]
    return cmd


def planner_command(sim):
    cmd = [
        PY,
        str(APP / "gear_sonic/scripts/pc2_kplanner_onnx.py"),
        "--onnx",
        str(PLANNER),
        "--planner-mode",
        "slow_walk",
        "--cmd-bind",
        "--replan-threshold-frames",
        "48",
        "--warmup-qpos",
        str(ANCHOR),
        "--primitives-pkl",
        str(APP / "planner_stack/models/x2_planner_primitives.pkl"),
        "--dances-dir",
        str(APP / "planner_stack/models/dances_x2m2"),
        "--playing-yaw-resync-dps",
        "10",
    ]
    if sim:
        cmd += [
            "--pub-host",
            "127.0.0.1",
            "--pub-port",
            "5656",
            "--cmd-port",
            "5663",
            "--arm-port",
            "5672",
            "--clip-cmd-port",
            "5668",
            "--clip-bind-host",
            "127.0.0.1",
            "--scan-guard-port",
            "0",
            "--x2-debug-port",
            "5657",
        ]
    elif not CPU_PC2:
        cmd += ["--ort-gpu"]
    return cmd


def watchdog_command(sim):
    return [
        PY,
        str(APP / "gear_sonic_deploy/scripts/x2_pose_watchdog.py"),
        "--upstream-host",
        "127.0.0.1",
        "--upstream-port",
        str(5656 if sim else 5556),
        "--upstream-topic",
        "pose",
        "--downstream-port",
        str(5658 if sim else 5558),
        "--downstream-topic",
        "pose",
        "--idle-x2m2",
        str(APP / "data/idle_stand.x2m2"),
        "--idle-stale-ms",
        "100",
        "--idle-mode",
        "blend",
        "--hold-last-secs",
        "0.05",
        "--blend-secs",
        "0.15",
        "--x2-debug-port",
        str(5657 if sim else 5557),
        "--downstream-host",
        "127.0.0.1",
    ]


def wait_listener(port, processes, check_stop, timeout=60):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        check_stop()
        for name, p in processes:
            if p.poll() is not None:
                fail(f"{name} 已退出；检查本次 logs 目录")
        r = subprocess.run(["ss", "-H", "-tln"], capture_output=True, text=True)
        if any(
            ln.split()[3].endswith(":" + str(port))
            for ln in r.stdout.splitlines()
            if len(ln.split()) > 3
        ):
            return
        time.sleep(0.25)
    fail(f"等待端口 {port} 超时，检查本次日志")


def run_log_path(group):
    # Microseconds + PID avoid truncating another launch in the same second.
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    return ROOT / "logs" / f"{group.rstrip('_')}_{stamp}_{os.getpid()}"


def log_event(path, message, required=False):
    stamp = datetime.datetime.now(datetime.timezone.utc).isoformat()
    try:
        with path.open("a", encoding="utf-8") as f:
            f.write(f"\n[{stamp}] {message}\n")
    except OSError:
        if required:
            raise
        # Logging failure must not interrupt controller cleanup.
        pass


class OutputCapture:
    """Mirror raw child output without ever reading or redirecting stdin.

    Use os.read rather than readline so Bash read -p prompts (no newline)
    appear immediately. Continue draining if either sink fails, so the
    logger cannot SIGPIPE the controller just because logging failed.
    """

    def __init__(self, pipe, path):
        self.pipe = pipe
        self.path = path
        self.thread = threading.Thread(target=self.drain, daemon=True)
        self.thread.start()

    def drain(self):
        disk = terminal = True
        try:
            while True:
                chunk = os.read(self.pipe.fileno(), 65536)
                if not chunk:
                    break
                if disk:
                    try:
                        with self.path.open("ab") as f:
                            f.write(chunk)
                    except OSError as exc:
                        disk = False
                        try:
                            print(f"日志写入失败 {self.path}: {exc}", file=sys.stderr, flush=True)
                        except OSError:
                            pass
                if terminal:
                    try:
                        sys.stdout.buffer.write(chunk)
                        sys.stdout.buffer.flush()
                    except OSError:
                        terminal = False
        finally:
            self.pipe.close()

    def finish(self):
        self.thread.join(timeout=3)
        if self.thread.is_alive():
            print(f"日志输出尚未关闭：{self.path}", file=sys.stderr, flush=True)


def foreground_logged(cmd, env, cwd, log):
    """Keep stdin inherited; supervise the process group and drain its output."""
    log.mkdir(parents=True, exist_ok=False)
    path = log / "output.log"
    print(f"日志：{path}", flush=True)
    log_event(path, "START " + shlex.join(cmd), required=True)
    pending = None
    handlers = {}
    stop_deadline = None

    def request_stop(sig, _frame):
        nonlocal pending
        if pending is None:
            pending = sig

    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, request_stop)
        p = subprocess.Popen(cmd, env=env, cwd=cwd, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, start_new_session=True)
        capture = None
        try:
            capture = OutputCapture(p.stdout, path)
            print(f"PID {p.pid}", flush=True)
            while p.poll() is None:
                if pending is not None and stop_deadline is None:
                    # Sender catches KeyboardInterrupt, so normalize TERM/HUP
                    # to INT and give it one bounded opportunity to flush.
                    signal_stack_group(p, signal.SIGINT)
                    stop_deadline = time.monotonic() + 8
                if stop_deadline is not None and time.monotonic() >= stop_deadline:
                    break
                try:
                    p.wait(timeout=0.2)
                except subprocess.TimeoutExpired:
                    continue
        finally:
            if p.poll() is None:
                stop_stack_child(cmd[0], p)
            if capture is not None:
                capture.finish()
            else:
                p.stdout.close()
            log_event(path, f"EXIT {p.returncode}")
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    if p.returncode is None:
        fail(f'进程 PID {p.pid} 未能退出；请检查 {log}')
    if p.returncode:
        raise SystemExit(p.returncode if p.returncode > 0 else 128 - p.returncode)


def stack(sim, headless=False, plan=False):
    if plan:
        return _stack(sim, headless, plan)
    lock = ROOT / 'logs' / ('.pico-sim-stack.lock' if sim else '.hardware-control.lock')
    with replace_session(lock):
        return _stack(sim, headless, plan)


def _stack(sim, headless=False, plan=False):
    if sim and ARCH != "x86_64":
        fail("仿真在操作电脑 x86_64 上启动")
    if not sim and ARCH != "aarch64":
        fail("实机 stack 必须在 SOC1 上启动")
    cfg = None if sim else config()
    env = runtime_env(sim, cfg)
    group = "sim_" if sim else cfg["ROBOT_NAME"] + "_"
    # Tracker needs the path when rendering --plan; do not make directories there.
    log = run_log_path(group)
    cmds = [("planner", planner_command(sim)), ("watchdog", watchdog_command(sim))]
    if sim:
        b = [
            PY,
            str(APP / "gear_sonic_deploy/scripts/x2_mujoco_ros_bridge.py"),
            "--with-omnihand",
            "--hand-zmq-host",
            "127.0.0.1",
            "--hand-zmq-port",
            "5658",
            "--robot-pose-pub-port",
            "5659",
            "--robot-pose-pub-host",
            "127.0.0.1",
            "--no-scene-zmq",
            "--init-pose",
            "default",
        ]
        if not headless:
            b += ["--viewer"]
        cmds += [("bridge", b), ("tracker", tracker_command(log, plan))]
    else:
        cmds += [
            (
                "hand_bridge",
                [
                    PY,
                    str(
                        APP
                        / "gear_sonic_deploy/src/x2/agi_x2_deploy_onnx_ref/scripts/x2_hand_zmq_to_aimdk_bridge.py"
                    ),
                    "--zmq-host",
                    "127.0.0.1",
                    "--zmq-port",
                    "5558",
                    "--zmq-topic",
                    "pose",
                ],
            ),
            ("deploy", ["bash", str(APP / "gear_sonic_deploy/start_x2_deploy_ritual.sh")]),
        ]
    if plan:
        print(
            "SIM localhost/domain77/CPU" if sim else
            f"SOC1 {'CPU' if CPU_PC2 else 'CUDA graph-high'} / interactive MC handoff"
        )
        for name, cmd in cmds:
            print(name + ": " + shlex.join(cmd))
        return
    check_build()
    check_hashes()
    if sim and not headless and not os.environ.get("DISPLAY"):
        fail("没有 DISPLAY，无法显示窗口；在桌面终端启动或使用 --headless")
    ports = (
        [5656, 5658, 5657, 5663, 5672, 5668, 5573, 5659]
        if sim
        else [5556, 5558, 5557, 5563, 5572, 5568, 5573]
    )
    if sim:
        reclaim_old_pico_stack(cmds, sim=True)
        port_free(ports)
    else:
        # Never restart a planner underneath an existing live controller.
        # The shared hardware lock handles new-version supervisors first.
        reclaim_old_pico_stack(cmds)
        port_free(ports)
    log.mkdir(parents=True, exist_ok=False)
    (log / "launch.json").write_text(
        json.dumps(
            {"sim": sim, "commands": cmds, "baseline": baseline_env(), "robot": cfg}, indent=2
        )
        + "\n"
    )
    supervise_stack(cmds, env, log, sim)


AUX_STOP_STEPS = ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 2))
DEPLOY_STOP_TIMEOUT = 70


class StackStopRequested(Exception):
    pass


def signal_stack_group(proc, sig):
    # Do not address a group by a PID that we have already reaped.
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass  # Raced with exit; caller still waits for the child.


def stop_stack_child(name, proc):
    for sig, timeout in AUX_STOP_STEPS:
        try:
            signal_stack_group(proc, sig)
            proc.wait(timeout=timeout)
            return True
        except subprocess.TimeoutExpired:
            continue
        except OSError as exc:
            print(f"无法回收 {name} (PID {proc.pid})：{exc}", file=sys.stderr, flush=True)
            return False
    print(f"{name} (PID {proc.pid}) 未能在限时内退出", file=sys.stderr, flush=True)
    return False


def supervise_stack(cmds, env, log, sim):
    procs = []
    captures = {}
    supervisor_log = log / "supervisor.log"

    def report(message, stream=sys.stdout):
        log_event(supervisor_log, message)
        try:
            print(message, file=stream, flush=True)
        except OSError:
            pass

    main = None
    stop_signal = None
    cleanup_ok = True
    handlers = {}

    def request_stop(signum, _frame):
        nonlocal stop_signal
        if stop_signal is None:
            stop_signal = signum

    def check_stop():
        if stop_signal is not None:
            raise StackStopRequested

    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, request_stop)
        report("日志目录：" + str(log))
        try:
            for name, cmd in cmds:
                check_stop()
                path = log / (name + ".log")
                log_event(path, "START " + shlex.join(cmd), required=True)
                interactive = name == "deploy"
                # Do not put Bash in a shell pipeline or forward terminal input
                # ourselves. The deploy shell keeps its original stdin and group.
                with path.open("ab") as dest:
                    try:
                        p = subprocess.Popen(
                            cmd, cwd=APP, env=env,
                            stdout=subprocess.PIPE if interactive else dest,
                            stderr=subprocess.STDOUT, start_new_session=True,
                        )
                    except OSError as exc:
                        log_event(path, f"START FAILED: {exc}")
                        raise
                procs.append((name, p))
                if name in ("tracker", "deploy"):
                    main = p
                if interactive:
                    captures[name] = OutputCapture(p.stdout, path)
                report(f"{name} PID {p.pid} -> {path}")
                check_stop()
                if name == "planner":
                    wait_listener(5656 if sim else 5556, procs, check_stop)
                elif name == "watchdog":
                    wait_listener(5658 if sim else 5558, procs, check_stop)
                elif name == "bridge":
                    time.sleep(2)
            while main.poll() is None:
                check_stop()
                for name, p in procs:
                    if p is not main and p.poll() is not None:
                        fail(name + " 退出；结束本次控制并检查日志")
                time.sleep(0.5)
        except StackStopRequested:
            report(f"STOP signal={stop_signal}")
        except (OSError, SystemExit) as exc:
            report(str(exc), sys.stderr)
            raise
        finally:
            if not sim and main is not None:
                if main.poll() is None:
                    report("正在请求正常停止；等待控制程序退出……")
                    try:
                        signal_stack_group(main, signal.SIGINT)
                    except OSError as exc:
                        report(f"无法通知控制进程 (PID {main.pid})：{exc}", sys.stderr)
                    try:
                        main.wait(timeout=DEPLOY_STOP_TIMEOUT)
                    except subprocess.TimeoutExpired:
                        report(
                            f"控制进程 (PID {main.pid}) 尚未退出；继续等待并保留参考和手桥。"
                            f"请现场核对 MC 状态。日志：{log}", sys.stderr,
                        )
                        main.wait()
                report(f"主程序已退出，状态 {main.returncode}；请现场确认 MC 状态。")
            for name, p in reversed(procs):
                if sim or p is not main:
                    if not stop_stack_child(name, p):
                        cleanup_ok = False
                if name in captures:
                    captures[name].finish()
                status = f"{name} PID {p.pid} EXIT {p.returncode}"
                log_event(log / (name + ".log"), status)
                report(status)
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    if not cleanup_ok:
        raise SystemExit(1)
    if main is not None and main.returncode:
        rc = main.returncode
        raise SystemExit(rc if rc > 0 else 128 - rc)
    if stop_signal is not None:
        raise SystemExit(128 + stop_signal)


def close_existing_pico_services():
    r = subprocess.run(
        ["ps", "-C", "RoboticsServiceProcess", "-o", "uid=,pid="], capture_output=True, text=True
    )
    if r.returncode not in (0, 1):
        fail("无法读取已有 Pico 接收服务：" + r.stderr)
    processes = [tuple(map(int, line.split())) for line in r.stdout.splitlines() if line.strip()]
    foreign = [pid for uid, pid in processes if uid != os.geteuid()]
    if foreign:
        fail(
            "已有 Pico 接收服务属于其他用户，请由该用户关闭后重试；PID "
            + ", ".join(map(str, foreign))
        )
    handles = {}
    try:
        for _, pid in processes:
            try:
                fd = os.pidfd_open(pid)
            except ProcessLookupError:
                continue
            handles[fd] = pid
            # The pidfd pins the process, preventing signals to a recycled PID.
            try:
                executable = Path(os.readlink(f"/proc/{pid}/exe"))
            except PermissionError:
                # A same-user non-dumpable process can deny exe inspection while
                # still allowing cmdline/comm reads and normal termination.
                try:
                    executable = Path(
                        os.fsdecode(Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0", 1)[0])
                    )
                    name = Path(f"/proc/{pid}/comm").read_text().strip()
                except FileNotFoundError:
                    continue
                except PermissionError:
                    fail(f"权限不足，无法核对旧接收服务 PID {pid}，已取消重启")
                if name != "RoboticsServiceProcess"[:15]:
                    fail(f"PID {pid} 的程序身份不匹配，已取消重启")
            except FileNotFoundError:
                continue
            if executable.name != "RoboticsServiceProcess":
                fail(f"PID {pid} 的程序身份不匹配，已取消重启")
        for fd, pid in handles.items():
            print(f"关闭已有 Pico 接收服务 PID {pid}…", flush=True)
            try:
                signal.pidfd_send_signal(fd, signal.SIGTERM)
            except ProcessLookupError:
                pass
            except PermissionError:
                fail(f"权限不足，无法关闭旧接收服务 PID {pid}，已取消重启")
        pending = set(handles)
        deadline = time.monotonic() + 15
        while pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                fail(
                    "旧接收服务未能退出，未启动新实例；PID "
                    + ", ".join(str(handles[fd]) for fd in pending)
                )
            exited, _, _ = select.select(list(pending), [], [], remaining)
            pending.difference_update(exited)
        if handles:
            print("旧接收服务已退出，在当前终端重新启动。", flush=True)
    finally:
        for fd in handles:
            os.close(fd)


def pico_service_path():
    default = ROOT / ".deps/pc_service/RoboticsServiceProcess"
    path = caller_path(os.environ.get("SONIC_PICO_SERVICE") or default)
    if not path.is_file() or not os.access(path, os.X_OK):
        fail(f"Pico 接收服务缺失或没有执行权限：{path}。请安装兼容版本并设置 SONIC_PICO_SERVICE。")
    return path


def service():
    if ARCH != "x86_64":
        fail("PC Service 运行在操作电脑")
    p = pico_service_path()
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = (
        ":".join(map(str, [p.parent, p.parent / "lib", p.parent / "SDK/x64" ]))
        + ":"
        + env.get("LD_LIBRARY_PATH", "")
    )
    with replace_session(ROOT / 'logs/.pico-service.lock'):
        close_existing_pico_services()
        print("XRoboToolkit PC Service：在本终端前台运行，Ctrl-C 退出；头显连接本电脑 LAN IP。", flush=True)
        foreground_logged([str(p)], env, p.parent, run_log_path("service"))


def pico(sim, extra, plan=False):
    if ARCH != "x86_64":
        fail("Pico sender 在操作电脑运行")
    host = "127.0.0.1" if sim else config()["SOC1_HOST"]
    blocked = [
        "--soc1-host",
        "--pc2-host",
        "--intent-port",
        "--planner-cmd-port",
        "--hand-port",
        "--x2-debug-port",
        "--teleop-route",
    ]
    if any(a.split("=", 1)[0] in blocked for a in extra):
        fail("目标/路线由此启动命令固定，请使用 pico-sim 或 pico-robot 选择")
    cmd = [
        PY,
        str(APP / "gear_sonic/scripts/pico_intent_sender.py"),
        "--soc1-host",
        host,
        "--planner-cmd-port",
        str(5663 if sim else 5563),
        "--hand-port",
        str(5672 if sim else 5572),
        "--x2-debug-port",
        str(5657 if sim else 5557),
    ] + extra
    # No alternate retarget/enhancement options exist in the frozen sender.
    if plan:
        print(shlex.join(cmd))
        return
    env = runtime_env(sim=True)
    if not sim:
        env.pop("ROS_LOCALHOST_ONLY", None)
        env.pop("ROS_DOMAIN_ID", None)
    print("Pico 目标：" + ("本地仿真" if sim else "机器人 " + host), flush=True)
    (ROOT / "logs/pico_tapes").mkdir(parents=True, exist_ok=True)
    env["PICO_TAPES_DIR"] = str(ROOT / "logs/pico_tapes")
    env["PYTHONUNBUFFERED"] = "1"
    with replace_session(ROOT / 'logs/.pico-sender.lock'):
        foreground_logged(cmd, env, None, run_log_path("pico-sim" if sim else "pico-robot"))


def main():
    if sys.argv[1:2] == ['locomotion']:
        module = APP / 'locomotion'
        env = runtime_env()
        env['PYTHONPATH'] = os.pathsep.join(map(str, (
            module, module / 'tools', module / 'x2_deploy_pkg', env['PYTHONPATH'],
        )))
        env['SONIC_LOCOMOTION_TRACKER'] = str(TRACKER)
        if ARCH == 'aarch64' and sys.argv[2:3] == ['real'] and '--plan' not in sys.argv[3:] and '--help' not in sys.argv[3:] and '-h' not in sys.argv[3:]:
            env['ROS_DOMAIN_ID'] = config()['ROS_DOMAIN_ID']
        os.execve(PY, [PY, str(module / 'scripts/sonic.py'), *sys.argv[2:]], env)
    p = argparse.ArgumentParser(description="X2 Ultra 遥操作：按角色安装、Pico 连接与本地仿真")
    sub = p.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("preflight")
    a.add_argument("--role", choices=["operator", "pc2"], required=True)
    a.add_argument("--full", action="store_true", help="保留兼容参数，始终执行完整预检")
    sub.add_parser("verify")
    sub.add_parser("models", help="准备 KPlanner 并校验 SONIC 模型")
    sub.add_parser("prepare-assets", help="准备本端资源")
    for name in ["sim", "stack"]:
        a = sub.add_parser(name)
        a.add_argument("--plan", action="store_true")
        if name == "sim":
            a.add_argument("--headless", action="store_true")
    sub.add_parser("service")
    for name in ["pico-sim", "pico-robot"]:
        a = sub.add_parser(name)
        a.add_argument("--plan", action="store_true")
        a.add_argument("sender_args", nargs=argparse.REMAINDER)
    a = sub.add_parser("configure")
    a.add_argument("--config", required=True)
    a.add_argument("--print-target", action="store_true")
    sub.add_parser("version")
    sub.add_parser("locomotion", help="步态资源、预检与运行")
    args = p.parse_args()
    if args.cmd == "preflight":
        preflight(args.role)
    elif args.cmd == "verify":
        check_hashes()
    elif args.cmd in ("models", "prepare-assets"):
        role = "operator" if ARCH == "x86_64" else "pc2"
        prepare_assets(role, args.cmd == "models")
    elif args.cmd == "version":
        print(json.loads((ROOT / "MANIFEST.json").read_text())["version"])
    elif args.cmd == "configure":
        cfg = config(args.config)
        if args.print_target and not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_.-]*", cfg["SOC1_USER"]):
            fail("SOC1_USER 不是有效的 SSH 用户名")
        if caller_path(args.config) != (ROOT / "config/robot.env").resolve():
            (ROOT / "config/robot.env").write_text(
                "\n".join(k + "=" + shlex.quote(v) for k, v in cfg.items()) + "\n"
            )
        if args.print_target:
            host = cfg["SOC1_HOST"]
            if ":" in host:
                host = f"[{host}]"
            print(f'{cfg["SOC1_USER"]}@{host}')
        else:
            print("已保存机器人配置")
    elif args.cmd in ["sim", "stack"]:
        stack(args.cmd == "sim", getattr(args, "headless", False), args.plan)
    elif args.cmd == "service":
        service()
    elif args.cmd.startswith("pico-"):
        extra = args.sender_args
        if extra and extra[0] == "--":
            extra = extra[1:]
        pico(args.cmd == "pico-sim", extra, args.plan)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        fail(str(exc))
