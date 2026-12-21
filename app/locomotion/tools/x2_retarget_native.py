"""Optional, explicitly built MuJoCo IK kernels; importing never compiles code.

The shared library owns a separate model/data pair loaded from the same XML.
No private Python MuJoCo addresses are used. A library is loaded only after its
source, wheel, architecture and binary provenance have been checked.
"""
from __future__ import annotations

import ctypes as ct
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import threading
import uuid
import weakref

import mujoco
import numpy as np
from scipy.optimize import OptimizeResult, least_squares

ROOT = Path(__file__).resolve().parents[1]
ABI_VERSION = 3
SOURCE_FILES = (
    "tools/native/x2_retarget_native.cpp",
    "tools/native/x2_retarget_native.h",
    "tools/x2_retarget_native.py",
)
BUILD_FILE = "x2_deploy_pkg/build_sonic_retarget_native.py"
DEFAULT_OUTPUT = ROOT / ".cache/sonic_retarget_native"
_DoublePointer = ct.POINTER(ct.c_double)
_IntPointer = ct.POINTER(ct.c_int)
_ErrorPointer = ct.POINTER(ct.c_char)


class _Frame(ct.Structure):
    _fields_ = [
        ("nactive", ct.c_int), ("nregularizers", ct.c_int),
        ("nleft_samples", ct.c_int), ("nright_samples", ct.c_int),
        ("active_qpos", _IntPointer), ("variable_dofs", _IntPointer),
        ("feet", _IntPointer), ("torso", ct.c_int), ("landmarks", _IntPointer),
        *[(name, _DoublePointer) for name in (
            "base", "desired_root", "target_feet", "target_foot_rot", "target_torso_rot",
            "target_landmarks", "foot_weights", "orientation_weights", "root_weights",
            "landmark_weights", "regularization_targets", "regularization_weights", "soles",
            "left_samples", "left_radii", "right_samples", "right_radii")],
        ("clearance", ct.c_double),
    ]


class _Options(ct.Structure):
    _fields_ = [("max_nfev", ct.c_int), ("ftol", ct.c_double),
                ("xtol", ct.c_double), ("gtol", ct.c_double)]


class _SolveResult(ct.Structure):
    _fields_ = [("cost", ct.c_double), *[(name, ct.c_int) for name in (
        "success", "nfev", "njev", "qp_iterations", "rejected_trials", "termination", "fallback_reason")]]


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def _wheel_files():
    if platform.system() != "Linux":
        raise RuntimeError("Native retarget compilation currently supports Linux MuJoCo wheels")
    wheel = Path(mujoco.__file__).resolve().parent
    include = wheel / "include"
    headers = sorted((include / "mujoco").rglob("*.h"))
    library = wheel / f"libmujoco.so.{mujoco.__version__}"
    if not library.is_file() or not (include / "mujoco/mujoco.h").is_file() or not headers:
        raise FileNotFoundError(f"MuJoCo wheel headers/library unavailable under {wheel}")
    header_hashes = {str(path.relative_to(include)): sha256(path) for path in headers}
    return include, library.resolve(), header_hashes


def _provenance(root):
    include, library, headers = _wheel_files()
    provenance = {
        "abi_version": ABI_VERSION,
        "machine": platform.machine(), "system": platform.system(),
        "pointer_bits": ct.sizeof(ct.c_void_p) * 8,
        "source_sha256": {relative: sha256(root / relative) for relative in SOURCE_FILES},
        "mujoco_version": mujoco.__version__, "mujoco_api_version": int(mujoco.mj_version()),
        "mujoco_library": library.name, "mujoco_library_sha256": sha256(library),
        "mujoco_headers_sha256": headers,
    }
    return provenance, include, library


def verify_native_sources(root):
    """Verify just this offline compiler's inputs; never import live deployment."""
    root = Path(root).resolve()
    manifest_path = root / "manifest.json"
    if not manifest_path.is_file():
        raise ValueError("Bundle manifest.json is missing; use --development only for a source checkout")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("schema_version") != 1 or not isinstance(manifest.get("files"), dict):
        raise ValueError("Invalid SONIC bundle manifest")
    for relative in (*SOURCE_FILES, BUILD_FILE):
        path = (root / relative).resolve()
        expected = manifest["files"].get(relative)
        if (not path.is_relative_to(root) or not isinstance(expected, str)
                or len(expected) != 64 or not path.is_file() or sha256(path) != expected):
            raise ValueError(f"Native build source is missing or differs from bundle manifest: {relative}")
    return sha256(manifest_path)


def _bind_library(path):
    library = ct.CDLL(str(path))
    for name in ("x2_native_abi_version", "x2_native_mujoco_header_version", "x2_native_mujoco_runtime_version"):
        function = getattr(library, name)
        function.argtypes, function.restype = [], ct.c_int
    if library.x2_native_abi_version() != ABI_VERSION:
        raise RuntimeError("Native retarget ABI version differs from the Python bridge; explicitly rebuild")
    for name, structure in (("x2_native_frame_size", _Frame), ("x2_native_options_size", _Options),
                            ("x2_native_result_size", _SolveResult)):
        function = getattr(library, name)
        function.argtypes, function.restype = [], ct.c_size_t
        if function() != ct.sizeof(structure):
            raise RuntimeError(f"Native retarget structure layout differs from ctypes: {name}")
    library.x2_native_create.argtypes = [ct.c_char_p, ct.POINTER(ct.c_void_p), _IntPointer, _IntPointer,
                                        _ErrorPointer, ct.c_size_t]
    library.x2_native_create.restype = ct.c_int
    library.x2_native_destroy.argtypes, library.x2_native_destroy.restype = [ct.c_void_p], None
    library.x2_native_evaluate.argtypes = [ct.c_void_p, ct.POINTER(_Frame), _DoublePointer,
                                          _DoublePointer, _DoublePointer, _ErrorPointer, ct.c_size_t]
    library.x2_native_evaluate.restype = ct.c_int
    library.x2_native_solve.argtypes = [ct.c_void_p, ct.POINTER(_Frame), _DoublePointer, _DoublePointer,
                                       _DoublePointer, ct.POINTER(_Options), _DoublePointer,
                                       ct.POINTER(_SolveResult), _ErrorPointer, ct.c_size_t]
    library.x2_native_solve.restype = ct.c_int
    library.x2_native_box_qp.argtypes = [ct.c_int, _DoublePointer, _DoublePointer, _DoublePointer,
                                        _DoublePointer, _DoublePointer, _IntPointer, _IntPointer,
                                        _IntPointer, _ErrorPointer, ct.c_size_t]
    library.x2_native_box_qp.restype = ct.c_int
    library.x2_native_preview_fit.argtypes = [ct.c_int, ct.c_int, _DoublePointer,
        _DoublePointer, _DoublePointer, _DoublePointer, ct.c_double, _DoublePointer,
        _IntPointer, _DoublePointer, _ErrorPointer, ct.c_size_t]
    library.x2_native_preview_fit.restype = ct.c_int
    library.x2_native_reference_project.argtypes = [ct.c_int, ct.c_int, _DoublePointer,
        ct.c_double, _DoublePointer, _DoublePointer, _DoublePointer, _DoublePointer,
        _DoublePointer, _DoublePointer, _ErrorPointer, ct.c_size_t]
    library.x2_native_reference_project.restype = ct.c_int
    version = int(mujoco.mj_version())
    if (library.x2_native_mujoco_header_version() != version
            or library.x2_native_mujoco_runtime_version() != version):
        raise RuntimeError("Native retarget MuJoCo header/runtime differs from this Python wheel; rebuild")
    return library


def build_native(output_dir=None, *, development=False, root=None):
    """Explicit offline C++ build. Publish one complete generation atomically."""
    root = Path(ROOT if root is None else root).resolve()
    manifest_hash = None if development else verify_native_sources(root)
    provenance, include, mujoco_library = _provenance(root)
    compiler = shutil.which("g++")
    if compiler is None:
        raise FileNotFoundError("g++ is required for the explicit native retarget build")
    version = subprocess.run([compiler, "--version"], check=True, text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT).stdout.splitlines()[0]
    output = Path(output_dir if output_dir is not None else root / ".cache/sonic_retarget_native").resolve()
    output.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=".building-", dir=output))
    generation = "build-" + _canonical_hash(provenance)[:12] + "-" + uuid.uuid4().hex[:12]
    final = output / generation
    try:
        library_path = stage / "libx2_retarget_native.so"
        command = [compiler, "-std=c++17", "-O3", "-DNDEBUG", "-fPIC", "-shared",
                   str(root / SOURCE_FILES[0]), "-I", str(include), "-I", str(root / "tools/native"),
                   str(mujoco_library), "-Wl,-rpath," + str(mujoco_library.parent),
                   "-Wl,-z,defs", "-o", str(library_path)]
        completed = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if completed.returncode:
            raise RuntimeError(f"Native retarget compilation failed ({completed.returncode}):\n{completed.stdout}")
        _bind_library(library_path)  # Verify ABI/version before any publication.
        # A source or wheel change during compilation invalidates the result.
        if _provenance(root)[0] != provenance:
            raise RuntimeError("Native retarget build inputs changed during compilation; rerun the build")
        # Recheck the bundle after compiling: a source may have changed between
        # the first manifest verification and the provenance snapshot above.
        if not development and verify_native_sources(root) != manifest_hash:
            raise RuntimeError("Native retarget bundle manifest changed during compilation; rerun the build")
        metadata = {
            "schema_version": 1, "created_utc": datetime.now(timezone.utc).isoformat(),
            "provenance": provenance, "compiler": {"path": compiler, "version": version, "command": command},
            "library_name": library_path.name, "library_sha256": sha256(library_path),
            "bundle_manifest_sha256": manifest_hash, "development": bool(development),
        }
        metadata_path = stage / "metadata.json"
        metadata_path.write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        # Readers follow current.json only after the directory contains both files.
        os.replace(stage, final)
        pointer = {"schema_version": 1, "generation": generation,
                   "metadata_sha256": sha256(final / "metadata.json")}
        with tempfile.NamedTemporaryFile(mode="w", prefix=".current-", suffix=".json", dir=output,
                                         encoding="utf-8", delete=False) as stream:
            pointer_path = Path(stream.name)
            json.dump(pointer, stream, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(pointer_path, output / "current.json")
        return {"library_path": str(final / library_path.name),
                "metadata_path": str(final / "metadata.json"), "metadata": metadata}
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def _load_native(library_dir=None):
    output = Path(DEFAULT_OUTPUT if library_dir is None else library_dir).resolve()
    pointer_path = output / "current.json"
    if not pointer_path.is_file():
        raise FileNotFoundError("Native retarget library is not built. Run "
                                "python3 x2_deploy_pkg/build_sonic_retarget_native.py "
                                "(--development for a source checkout).")
    pointer = json.loads(pointer_path.read_text(encoding="utf-8"))
    generation = pointer.get("generation")
    if (pointer.get("schema_version") != 1 or not isinstance(generation, str)
            or Path(generation).name != generation or generation in ("", ".", "..")):
        raise ValueError("Invalid native retarget current-generation pointer")
    directory = output / generation
    metadata_path = directory / "metadata.json"
    if directory.is_symlink() or metadata_path.is_symlink() or sha256(metadata_path) != pointer.get("metadata_sha256"):
        raise ValueError("Native retarget generation metadata is incomplete or has changed")
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    if metadata.get("schema_version") != 1 or metadata.get("provenance") != _provenance(ROOT)[0]:
        raise ValueError("Native retarget source/MuJoCo/architecture provenance is stale; explicitly rebuild")
    if metadata.get("library_name") != "libx2_retarget_native.so":
        raise ValueError("Invalid native retarget library name")
    library_path = directory / metadata["library_name"]
    if library_path.is_symlink() or sha256(library_path) != metadata.get("library_sha256"):
        raise ValueError("Native retarget shared-library hash differs from build metadata")
    return _bind_library(library_path), metadata


def _check_status(status, error, operation):
    if status == 0:
        return
    message = error.value.decode("utf-8", errors="replace") or f"status {status}"
    exception = ValueError if status in (1, 2) else RuntimeError
    raise exception(f"Native retarget {operation}: {message}")


def _array(value, shape, *, integer=False):
    raw = np.asarray(value)
    if raw.shape != shape or not np.isfinite(raw).all():
        raise ValueError(f"Native retarget expected finite array {shape}, got {raw.shape}")
    if integer and (np.any(raw < np.iinfo(np.int32).min) or np.any(raw > np.iinfo(np.int32).max)
                    or np.any(raw != np.floor(raw))):
        raise ValueError("Native retarget indices must be int32 integers")
    return np.ascontiguousarray(raw, dtype=np.int32 if integer else np.float64)


def _pointer(array):
    return array.ctypes.data_as(_IntPointer if array.dtype == np.int32 else _DoublePointer)


class NativeRetargeter:
    def __init__(self, xml_path, library_dir=None):
        self._lock = threading.RLock()
        self._handle = ct.c_void_p()
        self._frame = self._keepalive = self._problem_ref = None
        self._library, self.metadata = _load_native(library_dir)
        xml_path = Path(xml_path).resolve()
        nq, nv, error = ct.c_int(), ct.c_int(), ct.create_string_buffer(4096)
        status = self._library.x2_native_create(os.fsencode(xml_path), ct.byref(self._handle),
                                               ct.byref(nq), ct.byref(nv), error, len(error))
        if status:
            self.close()
            _check_status(status, error, "model creation")
        if not self._handle.value:
            raise RuntimeError("Native retarget returned an empty model handle")
        self.nq, self.nv = nq.value, nv.value
        self.metadata = {**self.metadata, "model": {"path": str(xml_path), "sha256": sha256(xml_path),
                                                  "nq": self.nq, "nv": self.nv}}

    def _require_open(self):
        if not self._handle.value:
            raise RuntimeError("Native retarget handle is closed")

    def _pack_frame(self, problem):
        self._require_open()
        if self._problem_ref is not None and self._problem_ref() is problem:
            return self._frame
        if problem.dst.model.nq != self.nq or problem.dst.model.nv != self.nv:
            raise ValueError("Native retarget model dimensions differ from the frame problem")
        n = len(problem.active)
        regularizers = 3 if problem.has_history else 1
        left, right = problem.dst.foot_samples
        entries = {
            "active_qpos": _array(problem.active_qpos, (n,), integer=True),
            "variable_dofs": _array(problem.variable_dofs, (n + 3,), integer=True),
            "feet": _array(problem.dst.feet, (2,), integer=True),
            "landmarks": _array(problem._landmark_ids, (6,), integer=True),
            "base": _array(problem.base, (self.nq,)),
            "desired_root": _array(problem.desired_root, (3,)),
            "target_feet": _array(problem.target_feet, (2, 3)),
            "target_foot_rot": _array(problem.target_foot_rot, (2, 3, 3)),
            "target_torso_rot": _array(problem.target_torso_rot, (3, 3)),
            "target_landmarks": _array(problem._landmark_targets, (6, 3)),
            "foot_weights": _array(problem.foot_weights, (2,)),
            "orientation_weights": _array(problem.orientation_weights, (2,)),
            "root_weights": _array(problem.root_weights, (3,)),
            "landmark_weights": _array(problem._landmark_weights.reshape(-1), (6,)),
            "regularization_targets": _array(problem._regularization_targets, (regularizers, n)),
            "regularization_weights": _array(problem._regularization_weights.reshape(-1), (regularizers,)),
            "soles": _array(problem.dst.soles, (2, 3)),
            "left_samples": _array(left, (len(left), 3)),
            "left_radii": _array(problem.dst.foot_radii[0], (len(left),)),
            "right_samples": _array(right, (len(right), 3)),
            "right_radii": _array(problem.dst.foot_radii[1], (len(right),)),
        }
        frame = _Frame(nactive=n, nregularizers=regularizers, nleft_samples=len(left),
                       nright_samples=len(right), torso=int(problem.torso), clearance=float(problem.cfg.clearance),
                       **{key: _pointer(value) for key, value in entries.items()})
        self._frame, self._keepalive, self._problem_ref = frame, entries, weakref.ref(problem)
        return frame

    def evaluate(self, problem, x, need_jac=True):
        with self._lock:
            frame = self._pack_frame(problem)
            x = _array(x, (frame.nactive + 3,))
            rows = 38 + frame.nactive * frame.nregularizers
            residual = np.empty(rows)
            jacobian = np.empty((rows, len(x))) if need_jac else None
            error = ct.create_string_buffer(4096)
            status = self._library.x2_native_evaluate(self._handle, ct.byref(frame), _pointer(x),
                _pointer(residual), None if jacobian is None else _pointer(jacobian), error, len(error))
            _check_status(status, error, "evaluation")
            if not np.isfinite(residual).all() or (jacobian is not None and not np.isfinite(jacobian).all()):
                raise ValueError("Native retarget returned nonfinite evaluation values")
            return residual, jacobian

    def _solve_native(self, frame, initial, lower, upper, options):
        output, result, error = np.empty_like(initial), _SolveResult(), ct.create_string_buffer(4096)
        status = self._library.x2_native_solve(self._handle, ct.byref(frame), _pointer(initial),
            _pointer(lower), _pointer(upper), ct.byref(options), _pointer(output), ct.byref(result), error, len(error))
        _check_status(status, error, "solve")
        return output, result

    def solve(self, problem, max_nfev, ftol, xtol, gtol):
        with self._lock:
            frame = self._pack_frame(problem)
            if (not isinstance(max_nfev, (int, np.integer)) or isinstance(max_nfev, bool) or max_nfev < 1
                    or not np.isfinite([ftol, xtol, gtol]).all() or min(ftol, xtol, gtol) < 0):
                raise ValueError("Native retarget needs a positive integer evaluation budget and finite tolerances")
            shape = (frame.nactive + 3,)
            initial, lower, upper = (_array(value, shape) for value in (problem.initial, problem.lower, problem.upper))
            if np.any(lower >= upper) or np.any(initial < lower) or np.any(initial > upper):
                raise ValueError("Native retarget requires a feasible initial point and nonempty finite bounds")
            output, result = self._solve_native(frame, initial, lower, upper, _Options(max_nfev, ftol, xtol, gtol))
            terminations = {0: "evaluation_budget", 1: "projected_gradient", 2: "stalled_step", 3: "relative_cost", 4: "trf_fallback"}
            fallback_names = {0: None, 1: "quadratic_factorization", 2: "quadratic_not_converged", 3: "nonpositive_predicted_decrease"}
            if (result.termination not in terminations or result.fallback_reason not in fallback_names
                    or result.success not in (0, 1) or not 1 <= result.nfev <= max_nfev
                    or not 0 <= result.njev <= result.nfev or result.qp_iterations < 0
                    or not 0 <= result.rejected_trials < result.nfev):
                raise RuntimeError("Native retarget returned invalid solver diagnostics")
            if (not np.isfinite(output).all() or not np.isfinite(result.cost) or result.cost < 0
                    or np.any(output < lower) or np.any(output > upper)):
                raise ValueError("Native retarget returned nonfinite or infeasible accepted output")
            needs_trf = result.termination == 4
            if (needs_trf != bool(result.fallback_reason)
                    or bool(result.success) != (result.termination in (1, 3))):
                raise RuntimeError("Native retarget returned inconsistent termination diagnostics")
            nfev, njev, cost, success = result.nfev, result.njev, result.cost, bool(result.success)
            if needs_trf:
                remaining = max_nfev - nfev
                if remaining < 1:
                    raise RuntimeError("Native retarget requested TRF without remaining evaluation budget")
                fallback = least_squares(problem.residual, output, jac=problem.jacobian,
                    bounds=(lower, upper), max_nfev=remaining, ftol=ftol, xtol=xtol, gtol=gtol)
                if not 1 <= fallback.nfev <= remaining or not 0 <= fallback.njev <= fallback.nfev:
                    raise RuntimeError("Native retarget TRF fallback exceeded its remaining evaluation budget")
                output, cost, success = fallback.x, float(fallback.cost), bool(fallback.success)
                nfev, njev = nfev + int(fallback.nfev), njev + int(fallback.njev)
                if (not np.isfinite(output).all() or not np.isfinite(cost) or cost < 0
                        or np.any(output < lower) or np.any(output > upper)):
                    raise ValueError("Native retarget TRF fallback returned invalid output")
            return OptimizeResult(x=output, cost=cost, success=success, nfev=nfev, njev=njev,
                termination=terminations[result.termination], qp_iterations=result.qp_iterations,
                rejected_trials=result.rejected_trials, fallback_reason=fallback_names[result.fallback_reason],
                native_nfev=result.nfev, native_njev=result.njev)

    def box_quadratic_step(self, hessian, gradient, lower, upper):
        with self._lock:
            self._require_open()
            gradient = np.asarray(gradient)
            if gradient.ndim != 1 or not len(gradient):
                raise ValueError("Native QP gradient must be a nonempty vector")
            size = len(gradient)
            hessian = _array(hessian, (size, size))
            gradient, lower, upper = (_array(value, (size,)) for value in (gradient, lower, upper))
            output, converged, iterations, factorization_failed = np.empty(size), ct.c_int(), ct.c_int(), ct.c_int()
            error = ct.create_string_buffer(4096)
            status = self._library.x2_native_box_qp(size, _pointer(hessian), _pointer(gradient),
                _pointer(lower), _pointer(upper), _pointer(output), ct.byref(converged), ct.byref(iterations),
                ct.byref(factorization_failed), error, len(error))
            _check_status(status, error, "box QP")
            if not np.isfinite(output).all():
                raise ValueError("Native QP returned a nonfinite step")
            return output, bool(converged.value), iterations.value, bool(factorization_failed.value)

    def preview_fit(self, reference, lower, upper, factor, rho):
        """Run the existing joint-preview ADMM iterations in one native call.

        Bounds already contain the committed first-pose/incoming-velocity
        terms. The processor retains its feasible fast path and final exact
        braking projection; this method only replaces its iterative fit.
        No mutable state is shared across speculative horizons.
        """
        with self._lock:
            self._require_open()
            reference = np.asarray(reference)
            if (reference.ndim != 2 or min(reference.shape) < 1
                    or reference.shape[0] > np.iinfo(np.int32).max // 3
                    or reference.shape[1] > np.iinfo(np.int32).max):
                raise ValueError("Native preview reference must be a nonempty frame-by-joint array")
            frames, joints = reference.shape
            reference = _array(reference, (frames, joints))
            lower, upper = (_array(value, (3 * frames, joints)) for value in (lower, upper))
            factor = _array(factor, (3, frames))
            if np.any(lower > upper) or np.any(factor[0] <= 0):
                raise ValueError("Native preview needs ordered bounds and positive Cholesky diagonal")
            if not np.isfinite(rho) or rho <= 0:
                raise ValueError("Native preview rho must be finite and positive")
            output = np.empty_like(reference)
            iterations, residual, error = ct.c_int(), ct.c_double(), ct.create_string_buffer(4096)
            status = self._library.x2_native_preview_fit(frames, joints, _pointer(reference),
                _pointer(lower), _pointer(upper), _pointer(factor), float(rho), _pointer(output),
                ct.byref(iterations), ct.byref(residual), error, len(error))
            _check_status(status, error, "preview fit")
            if (not np.isfinite(output).all() or not np.isfinite(residual.value)
                    or residual.value < 0 or not 1 <= iterations.value <= 500):
                raise ValueError("Native preview returned nonfinite values or invalid diagnostics")
            return output, iterations.value, residual.value

    def project(self, fitted, dt, initial_velocity, lower, upper, velocity_limit, acceleration):
        """Same causal final braking projection; preserve root and first pose.

        Only joint columns cross the native boundary. Buffers and work state
        belong to this synchronous call, never to a speculative horizon.
        """
        with self._lock:
            self._require_open()
            fitted = np.asarray(fitted)
            if (fitted.ndim != 2 or fitted.shape[1] != 38 or not len(fitted)
                    or len(fitted) > np.iinfo(np.int32).max):
                raise ValueError("Native reference projection expects frame-by-38 X2 poses")
            fitted = _array(fitted, fitted.shape)
            if not np.isfinite(dt) or dt <= 0:
                raise ValueError("reference timestep must be finite and positive")
            initial_velocity, lower, upper, velocity_limit, acceleration = (
                _array(value, (31,)) for value in (initial_velocity, lower, upper, velocity_limit, acceleration))
            positions = np.ascontiguousarray(fitted[:, 7:])
            output_positions = np.empty_like(positions)
            error = ct.create_string_buffer(4096)
            status = self._library.x2_native_reference_project(len(fitted), 31, _pointer(positions), float(dt),
                _pointer(lower), _pointer(upper), _pointer(velocity_limit), _pointer(acceleration),
                _pointer(initial_velocity), _pointer(output_positions), error, len(error))
            _check_status(status, error, "reference projection")
            if not np.isfinite(output_positions).all():
                raise ValueError("Native reference projection returned nonfinite positions")
            result = fitted.copy()
            result[:, 7:] = output_positions
            return result

    def close(self):
        with self._lock:
            if self._handle.value:
                self._library.x2_native_destroy(self._handle)
                self._handle = ct.c_void_p()
            self._frame = self._keepalive = self._problem_ref = None

    def __enter__(self):
        self._require_open()
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        if getattr(self, "_handle", None) is not None:
            self.close()
