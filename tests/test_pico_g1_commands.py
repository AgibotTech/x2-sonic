"""Pico freshness and diagnostics regressions; no model, ROS or robot I/O."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import msgpack


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app/gear_sonic/scripts"))
from pico_g1_commands import ROBOT_MONOTONIC_KEY, PicoInputDiagnostics, decode_hands, translate  # noqa: E402


class CommandFreshnessTests(unittest.TestCase):
    def packet(self, **changes):
        message = dict(
            intent="locomotion",
            magnitude="continuous",
            source="vr",
            sent_at=100.0,
            stick_fwd=0.2,
            stick_side=0.0,
            stick_yaw=0.0,
            **{ROBOT_MONOTONIC_KEY: 49.95},
        )
        message.update(changes)
        return [b"planner_cmd", json.dumps(message).encode()]

    def test_echo_tolerates_wall_clock_offset_and_jumps(self):
        for offset in (0.0, 0.78, 1.86, -10.0, 3600.0):
            with self.subTest(offset=offset):
                result = translate(self.packet(sent_at=100 + offset), 100, now_mono=50)
                self.assertAlmostEqual(result["vx"], 0.2)
                self.assertAlmostEqual(result["ttl"], 0.4)

    def test_echo_age_consumes_command_ttl(self):
        result = translate(self.packet(**{ROBOT_MONOTONIC_KEY: 49.7}), 100, now_mono=50)
        self.assertAlmostEqual(result["ttl"], 0.15)

    def test_expired_echo_never_falls_back_to_fresh_wall_time(self):
        self.assertIsNone(translate(self.packet(**{ROBOT_MONOTONIC_KEY: 49.6}), 100, now_mono=50))

    def test_command_age_limit_is_preserved(self):
        self.assertIsNotNone(
            translate(self.packet(**{ROBOT_MONOTONIC_KEY: 49.651}), 100, now_mono=50)
        )
        self.assertIsNone(translate(self.packet(**{ROBOT_MONOTONIC_KEY: 49.649}), 100, now_mono=50))

    def test_future_echo_is_rejected(self):
        self.assertIsNone(translate(self.packet(**{ROBOT_MONOTONIC_KEY: 50.01}), 100, now_mono=50))

    def test_invalid_or_missing_feedback_does_not_use_legacy_time(self):
        for stamp in (None, True, "49.95", float("nan"), float("inf"), -1):
            with self.subTest(stamp=stamp):
                self.assertIsNone(
                    translate(self.packet(**{ROBOT_MONOTONIC_KEY: stamp}), 100, now_mono=50)
                )

    def test_default_monotonic_is_the_receiver_clock(self):
        with patch("pico_g1_commands.time.monotonic", return_value=50):
            self.assertAlmostEqual(translate(self.packet(), 5000)["ttl"], 0.4)

    def test_legacy_sender_keeps_original_clock_window(self):
        parts = self.packet()
        data = json.loads(parts[1])
        del data[ROBOT_MONOTONIC_KEY]
        for age, accepted in ((0.02, True), (0.349, True), (0.351, False), (-0.101, False)):
            with self.subTest(age=age):
                data["sent_at"] = 100 - age
                result = translate([parts[0], json.dumps(data).encode()], 100, now_mono=50)
                self.assertEqual(result is not None, accepted)

    def test_timestamp_still_required_and_finite(self):
        for value in (None, True, "100", float("nan"), float("inf")):
            with self.subTest(value=value):
                self.assertIsNone(translate(self.packet(sent_at=value), 100, now_mono=50))

    def test_velocity_mapping_is_unchanged(self):
        result = translate(
            self.packet(stick_fwd=-0.5, stick_side=0.5, stick_yaw=-0.3), 100, now_mono=50
        )
        self.assertAlmostEqual(result["vx"], -0.15)
        self.assertAlmostEqual(result["vy"], -0.4)
        self.assertAlmostEqual(result["yaw_rate"], 0.24)

    def test_idle_rearm_and_both_stop_commands_are_preserved(self):
        result = translate(self.packet(intent="idle", deadman_released=True), 100, now_mono=50)
        self.assertTrue(result["deadman_released"])
        self.assertTrue(result["pico_stop"])
        for magnitude, field in (("soft", "soft_stop"), ("damp", "estop")):
            result = translate(self.packet(intent="estop", magnitude=magnitude), 100, now_mono=50)
            self.assertTrue(result[field])

    def test_invalid_wire_and_control_values_are_rejected(self):
        for parts in (
            [],
            [b"planner_cmd"],
            [b"wrong", b"{}"],
            [b"planner_cmd", b"{"],
            [b"planner_cmd", b"x" * 4097],
            self.packet(source="other"),
            self.packet(stick_fwd=True),
            self.packet(stick_side=1.01),
            self.packet(stick_yaw=float("nan")),
            self.packet(magnitude="default"),
        ):
            with self.subTest(parts=repr(parts)[:80]):
                self.assertIsNone(translate(parts, 100, now_mono=50))


class HandFreshnessTests(unittest.TestCase):
    def packet(self, **changes):
        data = {
            "left_hand_q": [0.0] * 10,
            "right_hand_q": [1.0] * 10,
            "ts": 101.86,
            ROBOT_MONOTONIC_KEY: 49.95,
        }
        data.update(changes)
        return [b"hand_finger_cmd", msgpack.packb(data)]

    def test_hand_echo_ignores_wall_clock_offset(self):
        result = decode_hands(self.packet(), 100, now_mono=50)
        self.assertEqual(result, [[0.0] * 10, [1.0] * 10])

    def test_expired_future_and_missing_feedback_reject_hands(self):
        for stamp in (49.54, 50.01, None, float("nan")):
            self.assertIsNone(
                decode_hands(self.packet(**{ROBOT_MONOTONIC_KEY: stamp}), 100, now_mono=50)
            )

    def test_hand_clock_window_is_not_replaced_by_command_window(self):
        self.assertIsNotNone(
            decode_hands(self.packet(**{ROBOT_MONOTONIC_KEY: 49.56}), 100, now_mono=50)
        )

    def test_legacy_hands_and_malformed_joints(self):
        packet = self.packet(ts=99.98)
        data = msgpack.unpackb(packet[1])
        del data[ROBOT_MONOTONIC_KEY]
        self.assertIsNotNone(decode_hands([packet[0], msgpack.packb(data)], 100, now_mono=50))
        self.assertIsNone(decode_hands(self.packet(left_hand_q=[0.0] * 9), 100, now_mono=50))


class DiagnosticsTests(unittest.TestCase):
    def test_received_decoded_applied_and_blocked_are_distinct(self):
        diagnostic = PicoInputDiagnostics()
        packet = CommandFreshnessTests().packet()
        translate(packet, 100, now_mono=50, diagnostics=diagnostic)
        diagnostic.block("release_left_trigger")
        expired = CommandFreshnessTests().packet(**{ROBOT_MONOTONIC_KEY: 49.5})
        translate(expired, 100, now_mono=50, diagnostics=diagnostic)
        diagnostic.applied()
        snapshot = diagnostic.snapshot()
        self.assertEqual(snapshot["received"]["command"], 2)
        self.assertEqual(snapshot["decoded"]["command"], 1)
        self.assertEqual(snapshot["applied_commands"], 1)
        self.assertEqual(snapshot["blocked"]["release_left_trigger"], 1)
        self.assertEqual(snapshot["rejected"]["command:robot_feedback_stale"], 1)
        self.assertEqual(snapshot["last_rejection"], "")
        json.dumps(snapshot, allow_nan=False)

    def test_missing_feedback_has_an_explicit_reason(self):
        diagnostic = PicoInputDiagnostics()
        translate(
            CommandFreshnessTests().packet(**{ROBOT_MONOTONIC_KEY: None}),
            100,
            now_mono=50,
            diagnostics=diagnostic,
        )
        self.assertEqual(diagnostic.last_rejection, "waiting_robot_feedback")

    def test_status_logging_is_rate_limited_and_names_rearm_condition(self):
        diagnostic = PicoInputDiagnostics()
        translate(CommandFreshnessTests().packet(), 100, now_mono=50, diagnostics=diagnostic)
        output = io.StringIO()
        with redirect_stdout(output):
            for now in (10.0, 10.1, 10.9, 11.0):
                diagnostic.log(
                    now, gate_open=True, neutral_ready=False, soft_stop=False, recovering=False
                )
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 2)
        self.assertIn("state=release_left_trigger", lines[0])
        self.assertIn("freshness=robot_feedback", lines[0])


if __name__ == "__main__":
    unittest.main()
