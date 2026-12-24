"""Decode Pico input using echoed Tracker time instead of cross-host wall clocks."""

from collections import Counter
import json
import math
import time


COMMAND_TTL = 0.45
ROBOT_MONOTONIC_KEY = "robot_monotonic_s"


def _finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _age(message, now, now_mono, timestamp_key, max_age):
    sent = message.get(timestamp_key)
    if not _finite_number(sent):
        return None, "invalid_timestamp", {}
    details = {"wall_age_s": now - sent}
    if ROBOT_MONOTONIC_KEY in message:
        stamp = message[ROBOT_MONOTONIC_KEY]
        details["freshness"] = "robot_feedback"
        if stamp is None:
            return None, "waiting_robot_feedback", details
        if not _finite_number(stamp) or stamp <= 0:
            return None, "invalid_robot_timestamp", details
        # Tracker and Planner share the Linux host clock. This is an echoed
        # Tracker steady-clock sample, never the operator PC's monotonic time.
        age = (time.monotonic() if now_mono is None else now_mono) - stamp
        future_tolerance = 0.001
    else:
        # Explicit legacy mode still requires synchronized wall clocks. A bad
        # or expired robot echo must never fall back to wall-clock acceptance.
        details["freshness"] = "wall_clock"
        age = now - sent
        future_tolerance = 0.1
    details["age_s"] = age
    if not math.isfinite(age):
        return None, "invalid_age", details
    if age < -future_tolerance:
        return None, details["freshness"] + "_future", details
    if age > max_age:
        return None, details["freshness"] + "_stale", details
    return max(0.0, age), "", details


def _translate(parts, now, now_mono):
    if len(parts) != 2 or parts[0] != b"planner_cmd" or len(parts[1]) > 4096:
        return None, "invalid_wire", {}
    try:
        msg = json.loads(parts[1])
        if not isinstance(msg, dict) or msg.get("source") != "vr":
            return None, "invalid_source", {}
        age, reason, details = _age(msg, now, now_mono, "sent_at", COMMAND_TTL - 0.1)
        if age is None:
            return None, reason, details
        intent = msg.get("intent")
        out = dict(vx=0.0, vy=0.0, yaw_rate=0.0, mode=1, ttl=COMMAND_TTL - age, pico_stop=True)
        if intent == "estop":
            out["estop" if msg.get("magnitude") == "damp" else "soft_stop"] = True
        elif msg.get("vr_release") is True or intent == "idle":
            out["deadman_released"] = msg.get("deadman_released") is True
        elif intent == "locomotion" and msg.get("magnitude") == "continuous":
            axes = [msg[k] for k in ("stick_fwd", "stick_side", "stick_yaw")]
            if not all(_finite_number(axis) and abs(axis) <= 1 for axis in axes):
                return None, "invalid_axes", details
            fwd, right, yaw_right = axes
            out.update(
                vx=fwd * (1.0 if fwd >= 0 else 0.3),
                vy=-0.8 * right,
                yaw_rate=-0.8 * yaw_right,
                pico_stop=not any(axes),
            )
        else:
            return None, "unsupported_intent", details
        return out, "", details
    except (ValueError, TypeError, KeyError, OverflowError, UnicodeError):
        return None, "invalid_payload", {}


def translate(parts, now, *, now_mono=None, diagnostics=None):
    result, reason, details = _translate(parts, now, now_mono)
    if diagnostics is not None:
        diagnostics.record("command", result is not None, reason, details)
    return result


def _decode_hands(parts, now, now_mono):
    if len(parts) != 2 or parts[0] != b"hand_finger_cmd" or len(parts[1]) > 4096:
        return None, "invalid_wire", {}
    import msgpack

    try:
        data = msgpack.unpackb(parts[1], raw=False)
        if not isinstance(data, dict):
            return None, "invalid_payload", {}
        age, reason, details = _age(data, now, now_mono, "ts", COMMAND_TTL)
        if age is None:
            return None, reason, details
        values = [data[key] for key in ("left_hand_q", "right_hand_q")]
        if not all(
            isinstance(hand, list) and len(hand) == 10 and all(_finite_number(v) for v in hand)
            for hand in values
        ):
            return None, "invalid_hand_joints", details
        return values, "", details
    except (ValueError, TypeError, KeyError, OverflowError, msgpack.UnpackException):
        return None, "invalid_payload", {}


def decode_hands(parts, now, *, now_mono=None, diagnostics=None):
    result, reason, details = _decode_hands(parts, now, now_mono)
    if diagnostics is not None:
        diagnostics.record("hand", result is not None, reason, details)
    return result


class PicoInputDiagnostics:
    """Bounded counters; at most one status line per second on the publisher."""

    def __init__(self):
        self.received = Counter()
        self.decoded = Counter()
        self.rejected = Counter()
        self.blocked = Counter()
        self.applied_commands = 0
        self.last = {}
        self.last_rejection = ""
        self.next_log = 0.0

    def record(self, channel, accepted, reason, details):
        self.received[channel] += 1
        self.last[channel] = dict(details, rejection=reason)
        if accepted:
            self.decoded[channel] += 1
        else:
            self.rejected[channel + ":" + reason] += 1
            if channel == "command":
                self.last_rejection = reason

    def block(self, reason):
        self.blocked[reason] += 1
        self.last_rejection = reason

    def applied(self):
        self.applied_commands += 1
        self.last_rejection = ""

    def snapshot(self):
        return dict(
            received=dict(self.received),
            decoded=dict(self.decoded),
            rejected=dict(self.rejected),
            blocked=dict(self.blocked),
            applied_commands=self.applied_commands,
            last=self.last.copy(),
            last_rejection=self.last_rejection,
        )

    def log(self, now, *, gate_open, neutral_ready, soft_stop, recovering):
        if now < self.next_log:
            return
        self.next_log = now + 1.0
        if not self.received["command"]:
            state = "no_packets"
        elif soft_stop:
            state = "soft_stop"
        elif not gate_open:
            state = "wait_tracker_ready"
        elif not neutral_ready:
            state = "release_left_trigger"
        elif recovering:
            state = "planner_recovery"
        else:
            state = self.last_rejection or "accepting"
        last = self.last.get("command", {})
        age = last.get("age_s")
        age_text = "n/a" if age is None else f"{age * 1000:.1f}"
        rejected = sum(v for k, v in self.rejected.items() if k.startswith("command:"))
        print(
            f"[pico_rx] rx={self.received['command']} decoded={self.decoded['command']} "
            f"applied={self.applied_commands} rejected={rejected} blocked={sum(self.blocked.values())} "
            f"state={state} freshness={last.get('freshness', 'unknown')} age_ms={age_text} "
            f"last_rejection={self.last_rejection or 'none'}",
            flush=True,
        )
