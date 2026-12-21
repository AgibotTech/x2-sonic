"""Verbatim pre-enhancement live source, without standalone sim driver."""
from __future__ import annotations
import threading,time
from pathlib import Path
from collections import deque
import numpy as np
from gear_sonic.scripts.pico_manager_thread_server import compute_from_body_poses
SMPL_PARENTS=[-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19,20,21]
SMPL_WINDOW=10
SMPL_DT=0.02
DELAY_S=0.18
_CUE_DIR=None

class LiveSmplSource:
    """Poll thread: xrt (or tape replay) -> 50 Hz ring of smpl frames."""

    def __init__(self, tape_replay: str | None = None, loop: bool = True):
        if tape_replay:
            from gear_sonic.utils.teleop.pico_tape import TapeXrt
            self.xrt = TapeXrt(tape_replay, loop=loop)
        else:
            import xrobotoolkit_sdk as xrt
            self.xrt = xrt
        self.xrt.init()
        self._grips = (0.0, 0.0)
        # Session capture (live mode): raw body frames in pico_tape format
        # so the offline pipeline (tape->SMPL->retarget->fine-tune corpus)
        # consumes live sessions directly. Tape replay never re-records.
        self.record = tape_replay is None
        self.rec_gate = False      # main sets True only while ENGAGED
        self._rec_stamps: list[int] = []
        self._rec_body: list[np.ndarray] = []
        self._rec_grips: list[tuple[float, float]] = []
        # FULL-SESSION recorder (operator 2026-09-05: "the replay has to
        # capture all the activity, not just something between engage/
        # disengage"): every device sample with EVERY control — body,
        # headset/controller poses, sticks, buttons, triggers, grips — in
        # the pico_tape field layout, so TapeXrt replays the whole session
        # (mode chord, stick walks, B toggles, grips) through the live
        # decoder. X long-press starts it, Y long-press stops it (sender).
        self.full_on = False
        self._full: dict[str, list] = {k: [] for k in
                                       ("stamp_ns", "body", "body_ok", "headset", "lctrl",
                                        "rctrl", "axes", "buttons", "analog")}
        self._ring: deque = deque(maxlen=128)  # (t_mono, joints(24,3), quat_wxyz)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._last_stamp = None
        # Body-stream freshness (2026-09-01): the Pico SDK can freeze the
        # body solve (cached pose re-served, or stamps stop) while grips
        # and controllers stay live. Nothing downstream could tell -- a
        # full sim session tracked one byte-identical, 26deg-pitched frame
        # for 25 minutes and fell at every engage. Track (a) when we last
        # APPENDED a frame and (b) whether recent appends are IDENTICAL,
        # so callers can refuse to treat a frozen mannequin as an operator.
        self._last_append_t = 0.0
        self._prev_body = None
        self._same_streak = 0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        grip_err = False
        while not self._stop.is_set():
            try:
                self._grips = (float(self.xrt.get_left_grip()),
                               float(self.xrt.get_right_grip()))
            except Exception as e:
                if not grip_err:
                    print(f"[grips] poll failed ({e!r}) — grip gesture "
                          "unavailable, use SPACE in the viewer", flush=True)
                    grip_err = True
            stamp = self.xrt.get_time_stamp_ns()
            if self.full_on and stamp and stamp != self._full_last_stamp:
                self._full_last_stamp = stamp
                try:
                    self._full_append(int(stamp))
                except Exception as e:
                    print(f"[session] full recorder poll failed ({e!r}) — stopping it", flush=True)
                    self.full_on = False
            if stamp and stamp != self._last_stamp and self.xrt.is_body_data_available():
                self._last_stamp = stamp
                body = np.asarray(self.xrt.get_body_joints_pose(), np.float64)
                if body.shape == (24, 7):
                    if self._prev_body is not None and np.array_equal(body, self._prev_body):
                        self._same_streak += 1
                    else:
                        self._same_streak = 0
                    self._prev_body = body.copy()
                    self._last_append_t = time.monotonic()
                    if self.record and self.rec_gate:
                        self._rec_stamps.append(int(stamp))
                        self._rec_body.append(body.astype(np.float32))
                        self._rec_grips.append(self._grips)
                    r = compute_from_body_poses(SMPL_PARENTS, "cpu", body)
                    with self._lock:
                        self._ring.append((
                            time.monotonic(),
                            r["smpl_joints_local"][0].numpy().astype(np.float32),
                            r["global_orient_quat"][0].numpy().astype(np.float32),
                            # local wrist rotvecs [L, R] in the forearm frame
                            # (SMPL joints 20/21) -> X2 wrist pitch/roll
                            np.asarray(r["pose_aa"][[20, 21]], np.float32),
                            # local neck/head rotvecs (SMPL joints 12/15)
                            # -> X2 head yaw (pico_intent_sender head_targets,
                            # 2026-09-08)
                            np.asarray(r["pose_aa"][[12, 15]], np.float32),
                        ))
            time.sleep(0.004)

    # -- full-session recorder ------------------------------------------------
    _full_last_stamp = None

    def _full_append(self, stamp: int) -> None:
        x = self.xrt; f = self._full
        body_ok = bool(x.is_body_data_available())
        body = (np.asarray(x.get_body_joints_pose(), np.float32) if body_ok
                else np.zeros((24, 7), np.float32))
        lx, ly = x.get_left_axis(); rx, ry = x.get_right_axis()
        f["stamp_ns"].append(stamp); f["body"].append(body); f["body_ok"].append(body_ok)
        f["headset"].append(np.asarray(x.get_headset_pose(), np.float32))
        f["lctrl"].append(np.asarray(x.get_left_controller_pose(), np.float32))
        f["rctrl"].append(np.asarray(x.get_right_controller_pose(), np.float32))
        f["axes"].append(np.asarray([lx, ly, rx, ry], np.float32))
        f["buttons"].append(np.asarray(
            [x.get_A_button(), x.get_B_button(), x.get_X_button(), x.get_Y_button(),
             x.get_left_axis_click(), x.get_right_axis_click()], np.uint8))
        f["analog"].append(np.asarray(
            [x.get_left_trigger(), x.get_right_trigger(), x.get_left_grip(), x.get_right_grip()],
            np.float32))

    def start_full(self) -> None:
        for v in self._full.values():
            v.clear()
        self._full_last_stamp = None
        self.full_on = True

    def full_frames(self) -> int:
        return len(self._full["stamp_ns"])

    def stop_full(self, path, **meta) -> int:
        """Write the full-session tape (pico_tape layout + metadata). Returns count."""
        self.full_on = False
        n = len(self._full["stamp_ns"])
        if n == 0:
            return 0
        arrays = {k: np.asarray(v) for k, v in self._full.items()}
        for v in self._full.values():
            v.clear()
        # Write in the BACKGROUND: a compressed save of a long record stalls the
        # caller (the sender's 50 Hz loop) for ~1 s -> intent + hand streams pause
        # -> the kplanner's arm-ingest link times out and the hands drop to the
        # wire default (2026-09-05: "why is Y opening the fingers?").
        def _write() -> None:
            try:
                np.savez_compressed(path, **arrays, full_session=True, **meta)
                print(f"[session] record written: {path} ({n} samples)", flush=True)
            except Exception as e:
                print(f"[session] record write FAILED: {path} ({e!r})", flush=True)
        threading.Thread(target=_write, name="session-record-write", daemon=False).start()
        return n

    def body_fresh(self, now: float, max_age_s: float = 1.2,
                   max_same: int = 50) -> bool:
        """True iff the body stream is ALIVE: a frame appended within
        max_age_s AND the last max_same appends were not all identical.
        max_age_s 1.2 (2026-09-01, was 0.5): real Wi-Fi drops body frames
        in sub-second bursts; riding them out means the robot holds the
        last human pose briefly -- benign -- instead of a mid-session
        forced disengage. True freezes are still caught by the streak.
        (max_same=50 ~ 1 s of a genuinely frozen solve; a real human is
        never bit-identical between solves.) Tape replay counts as fresh
        by construction -- tapes advance their own frames."""
        if self._last_append_t <= 0.0:
            return False
        return (now - self._last_append_t) < max_age_s \
            and self._same_streak < max_same

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)

    def save_session(self, path, clear: bool = False) -> int:
        """Write captured frames as a pico_tape-compatible npz. Returns count."""
        n = len(self._rec_stamps)
        if not n:
            return 0
        stamps, bodies, grips = (self._rec_stamps, self._rec_body,
                                 self._rec_grips)
        if clear:
            self._rec_stamps, self._rec_body, self._rec_grips = [], [], []
        analog = np.zeros((n, 4), np.float32)
        analog[:, 2:] = np.asarray(grips, np.float32)
        np.savez_compressed(
            path,
            stamp_ns=np.asarray(stamps, np.int64),
            body=np.stack(bodies),
            body_ok=np.ones(n, bool),
            headset=np.zeros((n, 7), np.float32),
            lctrl=np.zeros((n, 7), np.float32),
            rctrl=np.zeros((n, 7), np.float32),
            axes=np.zeros((n, 4), np.float32),
            buttons=np.zeros((n, 6), bool),
            analog=analog,
        )
        return n

    def grips(self) -> tuple[float, float]:
        return self._grips

    def age_s(self) -> float:
        with self._lock:
            if not self._ring:
                return float("inf")
            return time.monotonic() - self._ring[-1][0]

    def latest_wrist_aa(self) -> "np.ndarray | None":
        """Latest local wrist rotations, (2, 3) rotvec [left, right] in the
        forearm (elbow-joint) frame, from the Pico body tracking. None
        until the first frame (or for sources that carry no rotations)."""
        with self._lock:
            if not self._ring or len(self._ring[-1]) < 4:
                return None
            return self._ring[-1][3].copy()

    def latest_head_aa(self) -> "np.ndarray | None":
        """Latest local neck + head rotations, (2, 3) rotvec [neck(12),
        head(15)] in SMPL parent frames, from the Pico body tracking.
        None until the first frame (or for sources without rotations)."""
        with self._lock:
            if not self._ring or len(self._ring[-1]) < 5:
                return None
            return self._ring[-1][4].copy()

    def window(self, now: float) -> tuple[np.ndarray, np.ndarray] | None:
        """(joints (10,24,3), quats (10,4)) sampled at now-DELAY..now."""
        with self._lock:
            ring = list(self._ring)
        if len(ring) < 4:
            return None
        ts = np.array([r[0] for r in ring])
        want = now - DELAY_S + np.arange(SMPL_WINDOW) * SMPL_DT
        idx = np.searchsorted(ts, want, side="right") - 1
        idx = idx.clip(0, len(ring) - 1)
        joints = np.stack([ring[i][1] for i in idx])
        quats = np.stack([ring[i][2] for i in idx])
        return joints, quats

def _audio_cue(kind: str) -> None:
    """Room-audio engage/disengage cues (the Pico is open-ear; the SDK
    exposes no controller-haptics API). Voice clips ("Teleop engaged" /
    "Teleop disengaged", gTTS — regen recipe in
    gen_pc3_audio_prompts.py) when present in gear_sonic/data/audio/;
    synthesized beeps otherwise (engage = two short, disengage = one
    long low)."""
    global _CUE_DIR
    import subprocess
    import tempfile
    import wave
    try:
        audio_dir = Path(__file__).resolve().parents[1] / "data" / "audio"
        # Named cues (gen_pico_audio_cues.py: Quest-stack voices + gTTS):
        # cue_mode_off / mode_locomotion / mode_whole_body / record_started /
        # record_stopped / replay_started / replay_done / estop_activating /
        # estop_damping ...; "engage"/"disengage" keep the original clips.
        voice = audio_dir / f"cue_{kind}.wav"
        if not voice.is_file() and kind in ("engage", "disengage", "release"):
            voice = audio_dir / f"teleop_{'engaged' if kind == 'engage' else 'disengaged'}.wav"
        if voice.is_file():
            subprocess.Popen(["aplay", "-q", str(voice)],
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
            return
        if _CUE_DIR is None:
            _CUE_DIR = tempfile.mkdtemp(prefix="pico_cues_")
            sr = 22050
            for name, segs in (
                    ("engage", [(880.0, 0.15), (0.0, 0.2), (880.0, 0.15)]),
                    ("disengage", [(440.0, 1.0)])):
                samples = []
                for freq, dur in segs:
                    t = np.arange(int(sr * dur)) / sr
                    x = (0.6 * np.sin(2 * np.pi * freq * t)
                         if freq else np.zeros(len(t)))
                    samples.append(x)
                x = np.concatenate(samples)
                x = (x * 32767).astype(np.int16)
                with wave.open(f"{_CUE_DIR}/{name}.wav", "wb") as w:
                    w.setnchannels(1)
                    w.setsampwidth(2)
                    w.setframerate(sr)
                    w.writeframes(x.tobytes())
        subprocess.Popen(
            ["aplay", "-q", f"{_CUE_DIR}/{kind}.wav"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass
