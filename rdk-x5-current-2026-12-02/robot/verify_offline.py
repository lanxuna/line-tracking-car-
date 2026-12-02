"""Exercise the control and shutdown paths without opening serial or GPIO."""

import csv
import io
import itertools
import tempfile
import time
import unittest
import uuid
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

import line_follower as follower
import motion_diagnostics as diagnostics
from moto_test import run_basic_test
from motor_board import MotorBoard, motion_frame


ZERO = b"$pwm:0,0,0,0#"
STRAIGHT = b"$pwm:144,144,144,144#"
SPD_STRAIGHT = b"$spd:56,56,56,56#"
SPD_STOP = (b"$spd:0,0,0,0#", ZERO, ZERO)


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.rx = b""
        self.writes = []
        self.reject_motion = False
        self.fail_stop = False
        self.setting_reply = b"Set mtype:OK!\r\n"

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        data, self.rx = self.rx[:size], self.rx[size:]
        return data

    def write(self, data):
        self.writes.append(data)
        if data == b"$mtype:3#":
            self.rx += self.setting_reply
        if data == STRAIGHT and self.reject_motion:
            self.rx += b"fail,Command not found!"
        if data == ZERO and self.fail_stop:
            raise OSError("simulated unplug")
        return len(data)

    def close(self):
        self.is_open = False


class OfflineChecks(unittest.TestCase):
    def test_p30_delayed_center_and_shortcut_guard(self):
        gate = follower.MarkerCountGate(30)
        gate.count = 29
        self.assertFalse(gate.observe(True, "All black / marker", 0.0))
        self.assertFalse(gate.observe(False, "Left corner", .125))
        self.assertFalse(gate.observe(False, "Centered", .335))
        self.assertTrue(gate.observe(False, "Centered", .530))
        self.assertEqual(gate.count,30)
        self.assertFalse(gate.allows_entry(True,1.0))
        self.assertFalse(gate.allows_entry(True,2.6))
        self.assertFalse(gate.allows_entry(False,2.61))
        self.assertTrue(gate.allows_entry(True,2.62))

    def test_delayed_center_does_not_extend_other_marker_windows(self):
        for target,count in ((30,28),(4,0)):
            gate=follower.MarkerCountGate(target)
            gate.count=count
            gate.observe(True,"All black / marker",0.)
            gate.observe(False,"Left corner",.125)
            gate.observe(False,"Centered",.335)
            self.assertFalse(gate.observe(False,"Centered",.53))
            self.assertEqual(gate.count,count)

    def test_only_two_fast_turns_are_allowed_while_marker_count_is_unchanged(self):
        gate = follower.MarkerCountGate(30)
        gate.count = 18
        gate.observe = Mock(return_value=False)
        # Two real corners followed by a sampling bar with a short edge.
        # Keep the marker count frozen to reproduce the previous feedback loop.
        block = ["1000"] * 4 + ["0000"] * 16 + ["0001"] * 55 + ["1001"] * 120
        patterns = ["1001"] * 3 + block * 3
        with (tempfile.TemporaryDirectory() as folder,
              patch.object(follower, "MOTION_LOG_DIR", folder),
              patch.object(follower, "MarkerCountGate", return_value=gate)):
            self.run_trial(
                reads=[dict(zip(follower.DEFAULT_SENSOR_ORDER,map(int,b))) for b in patterns],
                duration=len(patterns)/200, corner_boost=True, control_hz=200, line_loss_hold=0,
                pwm_base=(500,500,525,500), pwm_corner_pivot=(500,500,-440,-400),
                pwm_left_corner_pivot=(-500,-500,440,400), pwm_corner_advance=.40,
                acute_after_markers=30, pwm_corner_exit_advance=.1, motion_log=True,
                expected_writes=lambda writes: None,
            )
            with next(Path(folder).glob("motion_*.csv")).open() as stream:
                rows=list(csv.DictReader(stream))
            starts = sum("PWM advance" in row["state"] and
                         (i == 0 or "PWM advance" not in rows[i-1]["state"])
                         for i,row in enumerate(rows))
            self.assertEqual(starts,2)

    def test_route_ordinary_corner_requires_the_expected_post_black_side(self):
        for count, edge, opposite, expected in (
            (2, "0001", "1000", "Left"), (6, "1000", "0001", "Right")
        ):
            gate = follower.MarkerCountGate(30)
            gate.count = count
            patterns = ["1001", opposite] + ["0000"] * 16 + [edge] * 55 + ["1001"] * 15 + ["1111"]
            with (tempfile.TemporaryDirectory() as folder,
                  patch.object(follower, "MOTION_LOG_DIR", folder),
                  patch.object(follower, "MarkerCountGate", return_value=gate)):
                self.run_trial(
                    reads=[dict(zip(follower.DEFAULT_SENSOR_ORDER,map(int,b))) for b in patterns],
                    duration=1.2, corner_boost=True, control_hz=200, line_loss_hold=0,
                    pwm_base=(500,500,525,500), pwm_corner_pivot=(500,500,-440,-400),
                    pwm_left_corner_pivot=(-500,-500,440,400), pwm_corner_advance=.40,
                    acute_after_markers=30, motion_log=True, expected_writes=lambda writes: None,
                )
                with next(Path(folder).glob("motion_*.csv")).open() as stream:
                    rows=list(csv.DictReader(stream))
                pivot=next(r for r in rows if "PWM pivot" in r["state"])
                self.assertTrue(pivot["state"].startswith(expected))

    def test_ordinary_post_crossing_side_overrides_old_corner_direction(self):
        for side, expected in (("0001", "Left"), ("1000", "Right")):
            # Latch the opposite direction before a black crossing. A
            # sub-350 ms exit edge must still commit the correct maneuver.
            initial = "1000" if side == "0001" else "0001"
            patterns = ["1001", initial] + ["0000"] * 16 + [side] * 55 + ["1001"] * 15 + ["1111"]
            with tempfile.TemporaryDirectory() as folder, patch.object(follower, "MOTION_LOG_DIR", folder):
                self.run_trial(
                    reads=[dict(zip(follower.DEFAULT_SENSOR_ORDER, map(int, b))) for b in patterns],
                    duration=1.2, corner_boost=True, control_hz=200, line_loss_hold=0,
                    pwm_base=(500,500,525,500), pwm_corner_pivot=(500,500,-440,-400),
                    pwm_left_corner_pivot=(-500,-500,440,400), pwm_corner_advance=.40,
                    motion_log=True, expected_writes=lambda writes: None,
                )
                with next(Path(folder).glob("motion_*.csv")).open() as stream:
                    rows=list(csv.DictReader(stream))
                advance=next(r for r in rows if "PWM advance" in r["state"])
                pivot=next(r for r in rows if "PWM pivot" in r["state"])
                self.assertTrue(advance["state"].startswith(expected))
                self.assertTrue(pivot["state"].startswith(expected))
                self.assertGreaterEqual(float(pivot["elapsed_time"])-float(advance["elapsed_time"]),.399)
                targets = "$pwm:-500,-500,440,400#" if expected == "Left" else "$pwm:500,500,-440,-400#"
                self.assertEqual(pivot["sent_frame"],targets)

    def test_acute_entry_commits_before_short_centered_return(self):
        # Failed-run pattern: 150 ms black, 230 ms edge, 50 ms centered,
        # then white. The pivot must still start and retain its timeout.
        patterns = ["1000"] * 10 + ["0000"] * 30 + ["0001"] * 46 + ["1001"] * 10 + ["1111"]
        with tempfile.TemporaryDirectory() as directory, patch.object(follower, "MOTION_LOG_DIR", directory):
            _, output = self.run_trial(
                reads=[dict(zip(follower.DEFAULT_SENSOR_ORDER, map(int, bits))) for bits in patterns],
                duration=6.0, control_hz=200, corner_boost=True, line_loss_hold=0,
                pwm_base=(500, 500, 525, 500), pwm_corner_pivot=(500, 500, -440, -400),
                pwm_corner_advance=0.35, acute_right_min_turn=1.2, acute_right_max_turn=4,
                acute_entry_ready=False, motion_log=True,
                expected_writes=lambda writes: self.assertIn(b"$pwm:500,500,-440,-400#", writes),
            )
            with next(Path(directory).glob("motion_*.csv")).open() as stream:
                rows = list(csv.DictReader(stream))
            advance = next(float(r["elapsed_time"]) for r in rows if "PWM advance" in r["state"])
            pivot = next(float(r["elapsed_time"]) for r in rows if "acute timed turn" in r["state"])
            search = next(float(r["elapsed_time"]) for r in rows if "acute line search" in r["state"])
            self.assertGreaterEqual(pivot - advance, 0.35 - 0.006)
            self.assertGreaterEqual(search - pivot, 1.2 - 0.006)
            self.assertFalse(any(r["event"] == "acute_right_completed" for r in rows))
        self.assertIn("Corner timed out", output)
        self.assertNotIn("zero-speed recheck", output)

    def test_route_profiles_verify_direction_before_final_leg(self):
        for start, sequence in (("P1", "LLRRLLRRLLRRLL"), ("P3", "RRLLRRLLRRLL"), ("P26", "LL")):
            gate = follower.RouteGate(start)
            self.assertIsNone(gate.observe(True, 0))
            self.assertIsNone(gate.observe(True, 1))
            self.assertEqual(gate.markers, 0)
            for direction in sequence:
                gate.complete_pivot(1 if direction == "R" else -1)
            self.assertEqual(gate.phase, "final_leg_markers")
            self.assertEqual(gate.turns, len(sequence))
        with self.assertRaisesRegex(RuntimeError, "sequence mismatch"):
            follower.RouteGate("P3").complete_pivot(-1)

    def test_route_final_leg_requires_four_separate_confirmed_markers_and_clear(self):
        gate = follower.RouteGate("P3")
        for direction in "RRLLRRLLRRLL":
            gate.complete_pivot(1 if direction == "R" else -1)
        gate.observe(True, 0)
        gate.observe(False, 0.02)
        self.assertEqual(gate.markers, 0)
        for i in range(4):
            t = i + 1.0
            gate.observe(True, t)
            self.assertEqual(gate.observe(True, t + 0.05), "route_marker_candidate")
            gate.observe(True, t + 0.4)
            self.assertEqual(gate.markers, i + 1)
            self.assertEqual(gate.phase, "final_leg_markers")
            gate.observe(False, t + 0.5)
            event = gate.observe(False, t + 0.61)
            self.assertEqual(event, "route_acute_armed" if i == 3 else None)
        self.assertEqual(gate.phase, "acute")

    def test_route_flag_requires_acute_configuration_before_hardware(self):
        with (patch("sys.argv", ["line_follower.py", "--route-start", "P1"]),
              patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
              self.assertRaises(SystemExit) as error):
            follower.main()
        self.assertEqual(error.exception.code, 2)
        app.assert_not_called()

    def test_all_patterns(self):
        order = follower.DEFAULT_SENSOR_ORDER
        for bits in itertools.product((0, 1), repeat=4):
            with self.subTest(bits=bits):
                result = follower.tracking_command(dict(zip(order, bits)), order, 0)
                left, right, _ = result
                self.assertTrue(0 <= left <= 144 and 0 <= right <= 144)
                inverted = dict(zip(order, (1 - bit for bit in bits)))
                self.assertEqual(result, follower.tracking_command(inverted, order, 1))
                mirror = follower.tracking_command(dict(zip(order, bits)), order[::-1], 0)
                self.assertEqual((left, right), (mirror[1], mirror[0]))
        for bits, expected in {
            "1001": (144, 144), "1011": (84, 108), "1101": (108, 84),
            "0011": (60, 108), "0111": (36, 108), "1110": (108, 36),
            "0000": (120, 120), "1111": (0, 0), "0110": (0, 0),
        }.items():
            sensors = dict(zip(order, map(int, bits)))
            self.assertEqual(follower.tracking_command(sensors, order, 0)[:2], expected)
        self.assertEqual(motion_frame("pwm", (144, 144, 144, 144)).encode(), STRAIGHT)
        self.assertEqual(motion_frame("spd", (1, 2, 3, 4)), "$spd:1,2,3,4#")

    def test_independent_left_pwm_arguments_validate_before_hardware(self):
        base = ["line_follower.py", "--drive-mode", "pwm", "--corner-boost",
                "--duration", "0.1", "--black-level", "0",
                "--sensor-order", "X1", "X2", "X3", "X4"]
        for options in (
            ["--pwm-left-corner-pivot", "-450", "-450", "440", "400"],
            ["--pwm-corner-pivot", "500", "500", "-440", "-400",
             "--pwm-left-corner-pivot", "450", "-450", "440", "400"],
            ["--pwm-corner-pivot", "500", "500", "-440", "-400",
             "--pwm-left-corner-pivot", "-601", "-450", "440", "400"],
        ):
            with (self.subTest(options=options), patch("sys.argv", [*base, *options]),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit) as error):
                follower.main()
            self.assertEqual(error.exception.code, 2)
            app.assert_not_called()
        with (patch("sys.argv", [*base, "--pwm-corner-pivot", "500", "500", "-440", "-400",
                                 "--pwm-left-corner-pivot", "-450", "-450", "440", "400"]),
              patch.object(follower, "LineFollower") as app):
            follower.main()
            self.assertEqual(app.call_args.kwargs["pwm_left_corner_pivot"], [-450, -450, 440, 400])
            app.return_value.run.assert_called_once()

    def test_invalid_control_frequency_rejected_before_hardware(self):
        for value in ("0", "49", "201", "nan", "inf"):
            with (self.subTest(value=value), patch("sys.argv", ["line_follower.py", "--control-hz", value]),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit) as error):
                follower.main()
            self.assertEqual(error.exception.code, 2)
            app.assert_not_called()

    def test_acute_right_ignores_early_center_then_returns_to_tracking(self):
        order = follower.DEFAULT_SENSOR_ORDER
        with (tempfile.TemporaryDirectory() as directory,
              patch.object(follower, "MOTION_LOG_DIR", directory)):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in ("1001", "0001", "1111", "1001")],
                duration=0.085, corner_boost=True, control_hz=200, line_loss_hold=0,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.04, motion_log=True,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:375,375,119,125#",
                                 b"$pwm:500,500,-440,-400#", b"$pwm:500,500,-440,-400#",
                                 b"$pwm:500,500,475,500#", ZERO, ZERO],
            )
            with next(Path(directory).glob("motion_*.csv")).open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            events = [r for r in rows if r["event"] == "acute_right_completed"]
            self.assertEqual(len(events), 1)
            self.assertGreaterEqual(float(events[0]["elapsed_time"]), 0.05)
            self.assertIn("acute timed turn", output)

    def test_acute_right_lock_survives_all_black_opposite_side(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001", "1000", "0000"] + ["0001"] * 12 + ["1111"]
        with patch.object(follower, "PWM_CORNER_CONFIRM_SECONDS", 0.04):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=0.1, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.03,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:375,375,119,125#",
                                 b"$pwm:500,500,475,500#", b"$pwm:281,281,0,0#",
                                 b"$pwm:500,500,-440,-400#", ZERO, ZERO],
            )
        self.assertNotIn("Left corner", output)

    def test_acute_approach_corrects_left_without_arming_a_right_corner(self):
        order = follower.DEFAULT_SENSOR_ORDER
        _, output = self.run_trial(
            reads=[dict(zip(order, map(int, bits))) for bits in ("1001", "0001", "0111", "0001")],
            duration=0.2, corner_boost=True, control_hz=200,
            pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
            acute_right_min_turn=0.04, acute_entry_ready=False,
            expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:125,125,356,375#", ZERO, ZERO],
        )
        self.assertIn("Left correction", output)
        self.assertNotIn("Right corner", output)
        self.assertNotIn("PWM pivot", output)

    def test_acute_entry_gate_ignores_a_brief_black_sample(self):
        order = follower.DEFAULT_SENSOR_ORDER
        _, output = self.run_trial(
            reads=[dict(zip(order, map(int, bits))) for bits in ("1001", "0000", "1001", "0001")],
            duration=0.04, corner_boost=True, control_hz=200,
            pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
            acute_right_min_turn=0.04, acute_entry_ready=False,
            expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:125,125,356,375#", ZERO, ZERO],
        )
        self.assertNotIn("Right corner", output)

    def test_acute_entry_gate_arms_on_sustained_black_then_completes(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001", "0001"] + ["0000"] * 10 + ["0001"] * 30 + ["1111"] + ["1001"] * 20
        with (tempfile.TemporaryDirectory() as directory, patch.object(follower, "MOTION_LOG_DIR", directory)):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=0.32, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.03, acute_entry_ready=False, pwm_corner_advance=0.005,
                motion_log=True,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:125,125,356,375#",
                                 b"$pwm:500,500,475,500#", b"$pwm:417,417,396,417#",
                                 b"$pwm:375,375,119,125#",
                                 b"$pwm:281,281,0,0#", b"$pwm:500,500,475,500#",
                                 b"$pwm:500,500,-440,-400#", b"$pwm:500,500,-440,-400#",
                                 b"$pwm:500,500,475,500#", ZERO, ZERO],
            )
            with next(Path(directory).glob("motion_*.csv")).open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            armed = [r for r in rows if r["event"] == "acute_right_entry_armed"]
            self.assertEqual(len(armed), 1)
            self.assertGreaterEqual(float(armed[0]["elapsed_time"]), 0.05)
            self.assertEqual(sum(r["event"] == "acute_right_completed" for r in rows), 1)

    def test_acute_entry_black_evidence_survives_corner_creation_without_loss(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001"] + ["0000"] * 11 + ["0001"] * 45
        with patch.object(follower, "PWM_CORNER_CONFIRM_SECONDS", 0.03):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=0.28, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.03, acute_entry_ready=False, pwm_corner_advance=0.005,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:417,417,396,417#",
                                 b"$pwm:375,375,119,125#", b"$pwm:281,281,0,0#",
                                 b"$pwm:500,500,475,500#", b"$pwm:500,500,-440,-400#", ZERO, ZERO],
            )
        self.assertIn("acute timed turn", output)
        self.assertNotIn("zero-speed recheck", output)

    def test_acute_trigger_survives_three_to_two_black_edge_readings(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001", "1000", "0000"] + ["0001"] * 4 + ["0011"] * 15
        with patch.object(follower, "PWM_CORNER_CONFIRM_SECONDS", 0.03):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=0.10, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.04, pwm_corner_advance=0.005,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:375,375,119,125#",
                                 b"$pwm:500,500,475,500#", b"$pwm:281,281,0,0#",
                                 b"$pwm:500,500,475,500#", b"$pwm:500,500,-440,-400#", ZERO, ZERO],
            )
        self.assertIn("Right corner / PWM advance", output)
        self.assertIn("acute timed turn", output)

    def test_acute_side_confirmation_resets_when_outer_edge_disappears(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001", "1000", "0000"] + ["0001"] * 4 + ["1011"] + ["0011"] * 5
        with patch.object(follower, "PWM_CORNER_CONFIRM_SECONDS", 0.03):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=0.065, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.04,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:375,375,119,125#",
                                 b"$pwm:500,500,475,500#", b"$pwm:281,281,0,0#", ZERO, ZERO],
            )
        self.assertNotIn("PWM advance", output)
        self.assertNotIn("acute timed turn", output)

    def test_acute_right_without_reacquisition_still_times_out(self):
        order = follower.DEFAULT_SENSOR_ORDER
        with patch.object(follower, "PWM_CORNER_PIVOT_SECONDS", 0.08):
            _, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in ("1001", "0001", "1111")],
                duration=0.2, corner_boost=True, control_hz=200,
                pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                acute_right_min_turn=0.04,
                expected_writes=[b"$pwm:500,500,475,500#", b"$pwm:375,375,119,125#",
                                 b"$pwm:500,500,-440,-400#", ZERO, ZERO],
            )
        self.assertIn("acute line search", output)
        self.assertIn("Corner timed out", output)

    def test_extended_acute_limit_is_separate_from_ordinary_limit(self):
        order = follower.DEFAULT_SENSOR_ORDER
        with patch.object(follower, "PWM_CORNER_PIVOT_SECONDS", 0.04):
            for minimum, limit, stop_time in ((0.02, 0.12, "+0.130s"), (None, 0.12, "+0.050s")):
                with self.subTest(minimum=minimum):
                    _, output = self.run_trial(
                        reads=[dict(zip(order, map(int, bits))) for bits in ("1001", "1000", "1111")],
                        duration=0.2, corner_boost=True, control_hz=200,
                        pwm_base=(500, 500, 475, 500), pwm_corner_pivot=(500, 500, -440, -400),
                        acute_right_min_turn=minimum, acute_right_max_turn=limit,
                        expected_writes=[b"$pwm:500,500,475,500#",
                                     *([b"$pwm:375,375,119,125#"] if minimum is not None else []),
                                     b"$pwm:500,500,-440,-400#", ZERO, ZERO],
                    )
                    self.assertIn(stop_time + " Stop requested", output)
                    self.assertIn("Corner timed out", output)

    def test_invalid_acute_maximum_rejected_before_hardware(self):
        base = ["line_follower.py", "--drive-mode", "pwm", "--corner-boost", "--duration", "10",
                "--pwm-corner-pivot", "500", "500", "-440", "-400", "--acute-right-min-turn", "1.2"]
        for value in ("1", "7", "nan", "inf"):
            with (self.subTest(value=value), patch("sys.argv", [*base, "--acute-right-max-turn", value]),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit) as error):
                follower.main()
            self.assertEqual(error.exception.code, 2)
            app.assert_not_called()

    def test_invalid_acute_parameters_rejected_before_hardware(self):
        base = ["line_follower.py", "--drive-mode", "pwm", "--corner-boost", "--duration", "10",
                "--pwm-corner-pivot", "500", "500", "-440", "-400"]
        for value in ("0", "-1", "3", "nan", "inf"):
            with (self.subTest(value=value), patch("sys.argv", [*base, "--acute-right-min-turn", value]),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit) as error):
                follower.main()
            self.assertEqual(error.exception.code, 2)
            app.assert_not_called()

    def test_exit_forward_still_obeys_global_duration(self):
        order = follower.DEFAULT_SENSOR_ORDER
        patterns = ["1001", "0001", "1111", "1001"]
        writes = []
        status, output = self.run_trial(
            reads=[dict(zip(order, map(int, bits))) for bits in patterns],
            duration=0.05, control_hz=200, corner_boost=True,
            pwm_base=(500, 500, 525, 500), pwm_corner_pivot=(500, 500, -440, -400),
            pwm_corner_exit_advance=0.1, expected_writes=lambda actual: writes.extend(actual),
        )
        self.assertEqual(status, 0, output)
        self.assertIn("+0.050s Stop requested", output)
        self.assertEqual(writes[-2:], [ZERO, ZERO])

    def test_exit_forward_options_rejected_before_hardware(self):
        for value in ("-1", "0.21", "nan", "inf", "0.1"):
            with (self.subTest(value=value),
                  patch("sys.argv", ["line_follower.py", "--pwm-corner-exit-advance", value]),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO()),
                  self.assertRaises(SystemExit)):
                follower.main()
            app.assert_not_called()

    def latest_trial(self, patterns, duration=0.15, **options):
        order = follower.DEFAULT_SENSOR_ORDER
        with tempfile.TemporaryDirectory() as directory, patch.object(follower, "MOTION_LOG_DIR", directory):
            writes = []
            status, output = self.run_trial(
                reads=[dict(zip(order, map(int, bits))) for bits in patterns],
                duration=duration, control_hz=200, corner_boost=True,
                pwm_base=(500, 500, 525, 500), pwm_corner_pivot=(500, 500, -440, -400),
                pwm_left_corner_pivot=(-500, -500, 440, 400), motion_log=True,
                expected_writes=lambda actual: writes.extend(actual), **options,
            )
            with next(Path(directory).glob("motion_*.csv")).open(newline="") as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(status, 0, output)
        self.assertEqual(writes[-2:], [ZERO, ZERO])
        return rows, writes, output

    def test_all_ordinary_patterns_exclude_known_stalled_hard_tuples(self):
        order = follower.DEFAULT_SENSOR_ORDER
        for values in itertools.product((0,1), repeat=4):
            left,right,_ = follower.tracking_command(dict(zip(order,values)),order,0,"pwm",corner_boost=True)
            targets=follower.wheel_targets(left,right,(500,500,525,500),
                right_pivot=(500,500,-440,-400),left_pivot=(-500,-500,440,400))
            self.assertNotIn(targets,((125,125,394,375),(375,375,131,125)))

    def test_corners_and_outer_sensor_corrections_are_immediately_calibrated(self):
        for bits,target in (("0001","$pwm:-500,-500,440,400#"),("0111","$pwm:-500,-500,440,400#"),
                            ("1000","$pwm:500,500,-440,-400#"),("1110","$pwm:500,500,-440,-400#")):
            with self.subTest(bits=bits):
                rows,writes,_=self.latest_trial(["1001"]+[bits]*20)
                first=next(r for r in rows if ''.join(r[k] for k in follower.DEFAULT_SENSOR_ORDER)==bits)
                self.assertEqual(first["sent_frame"],target)
                self.assertEqual(first["event"],"calibrated_strong_correction")
                self.assertNotIn(b"$pwm:125,125,394,375#",writes)
                self.assertNotIn(b"$pwm:375,375,131,125#",writes)

    def test_strong_mapping_is_not_limited_to_post_turn_window(self):
        patterns=["1001"]*120+["0001"]*20+["1001"]*3+["1000"]*20
        _,writes,_=self.latest_trial(patterns,duration=0.85)
        self.assertIn(b"$pwm:-500,-500,440,400#",writes)
        self.assertIn(b"$pwm:500,500,-440,-400#",writes)
        self.assertNotIn(b"$pwm:125,125,394,375#",writes)
        self.assertNotIn(b"$pwm:375,375,131,125#",writes)

    def test_center_mild_and_medium_mapping_is_unchanged(self):
        expected={"1001":(500,500,525,500),"1011":(292,292,394,375),"1101":(375,375,306,292),
                  "0011":(208,208,394,375),"1100":(375,375,219,208)}
        order=follower.DEFAULT_SENSOR_ORDER
        for bits,targets in expected.items():
            left,right,_=follower.tracking_command(dict(zip(order,map(int,bits))),order,0,"pwm",corner_boost=True)
            self.assertEqual(follower.wheel_targets(left,right,(500,500,525,500),
                right_pivot=(500,500,-440,-400),left_pivot=(-500,-500,440,400)),targets)

    def test_continuous_strong_correction_is_bounded(self):
        with patch.object(follower,"PWM_CORNER_PIVOT_SECONDS",0.08):
            rows,_,output=self.latest_trial(["1001","0111"],duration=0.2)
        self.assertIn("Calibrated strong correction timed out",output)
        self.assertLess(float(rows[-1]["elapsed_time"]),0.1)

    def test_exit_forward_and_multiple_corrections_continue(self):
        patterns=["1001","0001","1111","0111","0001","0000","1000"]+["1000"]*30
        rows,writes,_=self.latest_trial(patterns,duration=0.23,pwm_corner_exit_advance=0.1)
        release=[r for r in rows if r["event"]=="pwm_corner_exit_advance"]
        self.assertTrue(release)
        self.assertEqual(release[0]["sent_frame"],"$pwm:500,500,525,500#")
        self.assertTrue(any(float(r["elapsed_time"])>float(release[0]["elapsed_time"])+0.1
                            and r["event"]=="calibrated_strong_correction" for r in rows))
        self.assertNotIn(ZERO,writes[:-2])
        _,writes,output=self.latest_trial(["1001","0001","1001","1000","1001","0111","1001"],duration=0.06)
        self.assertIn("Test time elapsed",output)
        self.assertNotIn(ZERO,writes[:-2])

    def test_route_observation_does_not_change_ordinary_drive_frames(self):
        patterns=["1001","0001","1111","0111","0001","0000","1000"]+["1001"]*20
        _,plain,_=self.latest_trial(patterns,duration=0.16,pwm_corner_exit_advance=0.1)
        _,route,_=self.latest_trial(patterns,duration=0.16,pwm_corner_exit_advance=0.1,
                                  route_start="P26",acute_right_min_turn=0.04)
        self.assertEqual(plain,route)

    def run_trial(self, reads=None, reject=False, fail_stop=False, drive_mode="pwm",
                  duration=0.06, expected_writes=None, *, corner_boost=False,
                  corner_reverse=False, approach_spd=None, corner_pivot=False,
                  heavy_correction_spd=None, line_loss_hold=0.25, pid_gains=None,
                  motion_log=False, fail_motion=False, startup_pulse=False, pwm_base=None,
                  pwm_corner_search_scale=follower.CORNER_SEARCH_SPEED_SCALE, pwm_corner_pivot=None,
                  pwm_corner_advance=0.0, pwm_left_corner_pivot=None, control_hz=follower.CONTROL_HZ,
                  acute_right_min_turn=None, acute_right_max_turn=None, acute_entry_ready=True,
                  route_start=None, pwm_corner_exit_advance=0.0, acute_after_markers=None):
        app = follower.LineFollower(
            follower.DEFAULT_SENSOR_ORDER, 0, duration, drive_mode, corner_boost=corner_boost,
            corner_reverse=corner_reverse, approach_spd=approach_spd,
            corner_pivot=corner_pivot,
            heavy_correction_spd=heavy_correction_spd,
            pid_gains=pid_gains, motion_log=motion_log, line_loss_hold=line_loss_hold,
            startup_pulse=startup_pulse, pwm_base=pwm_base,
            pwm_corner_search_scale=pwm_corner_search_scale, pwm_corner_pivot=pwm_corner_pivot,
            pwm_corner_advance=pwm_corner_advance,
            pwm_left_corner_pivot=pwm_left_corner_pivot,
            control_hz=control_hz,
            acute_right_min_turn=acute_right_min_turn,
            acute_right_max_turn=(follower.PWM_CORNER_PIVOT_SECONDS
                                  if acute_right_max_turn is None else acute_right_max_turn),
            route_start=route_start, pwm_corner_exit_advance=pwm_corner_exit_advance,
            acute_after_markers=acute_after_markers,
        )
        link = FakeSerial()
        # Maneuver unit cases start after the entry gate; end-to-end entry
        # cases explicitly pass acute_entry_ready=False.
        if acute_right_min_turn is not None and route_start is None:
            app.acute_right_entry_seen = acute_entry_ready
        link.reject_motion = reject
        centered = dict(zip(follower.DEFAULT_SENSOR_ORDER, (1, 0, 0, 1)))
        app.motor.ser = link
        app.gpio = Mock()
        app.gpio_channels = list(follower.TRACKING_PINS.values())
        if fail_motion:
            app.motor.drive = Mock(side_effect=OSError("motion write failed"))
        if reads is None:
            levels = {pin: centered[name] for name, pin in follower.TRACKING_PINS.items()}
            app.gpio.input.side_effect = levels.__getitem__
        else:
            if not isinstance(reads, list):
                reads = [centered, reads]
            app.read_sensors = Mock(side_effect=itertools.chain(reads, itertools.repeat(reads[-1])))
        app.setup = Mock()
        link.fail_stop = fail_stop
        out = io.StringIO()
        clock = 0.0

        def sleep(seconds):
            nonlocal clock
            clock += seconds

        with (patch.object(follower, "setup_stop_signals"),
              patch.object(time, "monotonic", side_effect=lambda: clock),
              patch.object(time, "sleep", side_effect=sleep),
              redirect_stdout(out), redirect_stderr(out)):
            status = app.run()
        app.gpio.cleanup.assert_called_once_with([15, 18, 16, 11])
        self.assertFalse(link.is_open)
        if expected_writes is None:
            expected_writes = [SPD_STRAIGHT, *SPD_STOP] if drive_mode == "spd" else [STRAIGHT, ZERO, ZERO]
        if callable(expected_writes):
            expected_writes(link.writes)
        else:
            self.assertEqual(link.writes, expected_writes)
        return status, out.getvalue()

    def test_line_loss_hold_cli_validation(self):
        for value in (None, "0", "0.15", "-0.1", "nan", "inf", "-inf"):
            args = ["line_follower.py"]
            if value is not None:
                args.append(f"--line-loss-hold={value}")
            with (self.subTest(value=value), patch("sys.argv", args),
                  patch.object(follower, "LineFollower") as app, redirect_stderr(io.StringIO())):
                if value in (None, "0", "0.15"):
                    follower.main()
                    self.assertEqual(app.call_args.kwargs["line_loss_hold"],
                                     1.0 if value is None else float(value))
                else:
                    with self.assertRaises(SystemExit) as error:
                        follower.main()
                    self.assertEqual(error.exception.code, 2)
                    app.assert_not_called()

    def test_motion_log_preserves_all_cycles_and_unique_run_ids(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(follower, "MOTION_LOG_DIR", directory):
            for _ in range(2):
                status, output = self.run_trial(
                    drive_mode="spd", duration=0.38, approach_spd=12, heavy_correction_spd=16,
                    pid_gains=(1, 0, 0.05), motion_log=True,
                    expected_writes=[b"$spd:12,12,12,12#"] * 2 + list(SPD_STOP),
                )
                self.assertEqual(status, 0)
                self.assertIn("Motion command changes", output)
                self.assertLess(output.index("Stop frames written"), output.index("Motion log:"))
            paths = sorted(Path(directory).glob("*.csv"))
            self.assertEqual(len(paths), 2)
            for path in paths:
                run_id = path.stem.removeprefix("motion_")
                self.assertEqual(uuid.UUID(hex=run_id).hex, run_id)
                with path.open(newline="", encoding="utf-8") as stream:
                    reader = csv.DictReader(stream)
                    rows = list(reader)
                    self.assertEqual(tuple(reader.fieldnames), follower.MOTION_LOG_FIELDS)
                samples, stop = rows[:-1], rows[-1]
                self.assertEqual(len(samples), 19)
                self.assertEqual({row["RunID"] for row in rows}, {run_id})
                self.assertEqual({row["controller"] for row in rows}, {"PID"})
                self.assertEqual([samples[0][key] for key in ("Kp", "Ki", "Kd")], ["1", "0", "0.05"])
                for index, row in enumerate(samples):
                    self.assertAlmostEqual(float(row["elapsed_time"]), index * 0.02)
                    self.assertEqual("".join(row[name] for name in follower.DEFAULT_SENSOR_ORDER), "1001")
                    self.assertEqual((row["line_error"], row["left_target"], row["right_target"]),
                                     ("0.0", "12", "12"))
                    sent = index in (0, 13)
                    self.assertEqual(row["command_sent"], str(int(sent)))
                    self.assertEqual(row["sent_frame"], "$spd:12,12,12,12#" if sent else "")
                self.assertEqual(stop["event"], "stop_requested")
                self.assertEqual(stop["state"], "Test time elapsed")
                self.assertAlmostEqual(float(stop["elapsed_time"]), 0.38)

    def test_motion_log_records_hold_recheck_and_reacquisition(self):
        order = follower.DEFAULT_SENSOR_ORDER
        centered = dict(zip(order, (1, 0, 0, 1)))
        white = dict.fromkeys(order, 1)
        with tempfile.TemporaryDirectory() as directory, patch.object(follower, "MOTION_LOG_DIR", directory):
            status, _ = self.run_trial(
                reads=[centered, white, white, white, centered, centered, centered],
                duration=0.7, line_loss_hold=0.04, motion_log=True,
                expected_writes=[STRAIGHT, ZERO, ZERO, STRAIGHT, STRAIGHT, ZERO, ZERO],
            )
            self.assertEqual(status, 0)
            with next(Path(directory).glob("*.csv")).open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([row["event"] for row in rows[:7]],
                             ["", "line_lost", "line_lost", "recheck_stop_requested",
                              "line_recheck", "line_recheck", "line_reacquired"])
            self.assertEqual((rows[1]["left_target"], rows[1]["command_sent"], rows[1]["line_error"]),
                             ("144", "0", ""))
            self.assertAlmostEqual(float(rows[3]["elapsed_time"]), 0.06)
            self.assertEqual(rows[6]["command_sent"], "1")

    def test_motion_log_saved_after_interruption_or_fault(self):
        for failure, status, reason in (
            (KeyboardInterrupt(), 0, "Stop signal received"),
            (OSError("GPIO failed"), 1, "Run fault: GPIO failed"),
            (None, 1, "Run fault: motion write failed"),
        ):
            with (self.subTest(reason=reason), tempfile.TemporaryDirectory() as directory,
                  patch.object(follower, "MOTION_LOG_DIR", directory)):
                result, _ = self.run_trial(
                    reads=failure, motion_log=True, fail_motion=failure is None,
                    expected_writes=[ZERO, ZERO] if failure is None else None,
                )
                self.assertEqual(result, status)
                with next(Path(directory).glob("*.csv")).open(newline="", encoding="utf-8") as stream:
                    sample, stop = list(csv.DictReader(stream))
                self.assertEqual(stop["state"], reason)
                self.assertEqual(sample["command_sent"], "0" if failure is None else "1")
                if failure is None:
                    self.assertEqual(sample["left_target"], "144")
                    self.assertEqual(sample["sent_frame"], "")

    def test_motion_log_write_error_follows_stop(self):
        with patch.object(follower.LineFollower, "save_motion_log", side_effect=OSError("disk full")):
            status, output = self.run_trial(motion_log=True)
        self.assertEqual(status, 1)
        self.assertLess(output.index("Stop frames written"), output.index("Motion log write fault"))

    def test_deadline(self):
        status, output = self.run_trial()
        self.assertEqual(status, 0)
        self.assertIn("+0.060s Stop requested", output)
        self.assertIn("Test time elapsed", output)

    def test_spd_tracking_and_stop(self):
        order = follower.DEFAULT_SENSOR_ORDER
        for bits, expected in (
            ("1001", (56, 56)), ("1011", (8, 56)), ("1101", (56, 8)),
            ("0011", (4, 56)), ("0111", (0, 56)), ("1110", (56, 0)),
            ("0000", (56, 56)), ("1111", (0, 0)),
        ):
            readings = dict(zip(order, map(int, bits)))
            self.assertEqual(follower.tracking_command(readings, order, 0, "spd")[:2], expected)
        status, output = self.run_trial(drive_mode="spd")
        self.assertEqual(status, 0)
        self.assertIn("Test time elapsed", output)
        self.assertIn("1001 | Centered | 56/56", output)
        self.assertIn("Stop requested", output)
        status, output = self.run_trial(reads=dict.fromkeys(order, 1), drive_mode="spd", duration=0.35,
                                        expected_writes=[SPD_STRAIGHT, *SPD_STOP, *SPD_STOP])
        self.assertEqual(status, 0)
        self.assertIn("Lost line", output)

    def test_loss_and_shutdown(self):
        order = follower.DEFAULT_SENSOR_ORDER
        for readings, status, message in (
            (dict.fromkeys(order, 2), 1, "Invalid tracking GPIO"),
            (OSError("GPIO failed"), 1, "GPIO failed"),
            (KeyboardInterrupt(), 0, "Stop signal received"),
        ):
            with self.subTest(message=message):
                result, output = self.run_trial(reads=readings)
                self.assertEqual(result, status)
                self.assertIn(message, output)

    def test_recheck_recovers_only_once_after_three_stable_samples(self):
        order = follower.DEFAULT_SENSOR_ORDER
        centered = dict(zip(order, (1, 0, 0, 1)))
        white = dict.fromkeys(order, 1)
        right = dict(zip(order, (1, 1, 0, 1)))
        # The stable line appears after the old 500 ms window.
        readings = [centered] + [white] * 44 + [centered, right, right, right, white]
        status, output = self.run_trial(
            reads=readings, drive_mode="spd", duration=1.9,
            expected_writes=[SPD_STRAIGHT, *SPD_STOP, b"$spd:56,56,8,8#", *SPD_STOP],
        )
        self.assertEqual(status, 0)
        self.assertIn("+0.020s 1111 | Lost line / holding last command | 56/56", output)
        self.assertIn("+0.270s 1111 | Lost line / zero-speed recheck | 0/0", output)
        self.assertIn("1101 | Line reacquired / Right correction | 56/8", output)
        self.assertIn("Last zero-speed recheck sample (X1–X4): 1101", output)
        self.assertTrue(output.rstrip().endswith("Lost line"))

    def test_recheck_cannot_start_on_white_or_resume_after_deadline(self):
        order = follower.DEFAULT_SENSOR_ORDER
        centered = dict(zip(order, (1, 0, 0, 1)))
        white = dict.fromkeys(order, 1)
        _, output = self.run_trial(reads=[white, centered], expected_writes=[ZERO, ZERO])
        self.assertNotIn("zero-speed recheck", output)
        _, output = self.run_trial(
            reads=[centered] + [white] * 14 + [centered], drive_mode="spd", duration=0.55,
            expected_writes=[SPD_STRAIGHT, *SPD_STOP, *SPD_STOP],
        )
        self.assertIn("Lost line (zero-speed recheck ended)", output)
        self.assertNotIn("Line reacquired", output)

    def test_recheck_does_not_resume_without_a_clear_line(self):
        order = follower.DEFAULT_SENSOR_ORDER
        centered = dict(zip(order, (1, 0, 0, 1)))
        white = dict.fromkeys(order, 1)
        for unconfirmed in (white, dict.fromkeys(order, 0), dict(zip(order, (0, 1, 1, 0)))):
            with self.subTest(unconfirmed=unconfirmed):
                status, output = self.run_trial(
                    reads=[centered] + [white] * 14 + [unconfirmed], drive_mode="spd", duration=1.8,
                    expected_writes=[SPD_STRAIGHT, *SPD_STOP, *SPD_STOP],
                )
                self.assertEqual(status, 0)
                self.assertIn("Lost line (zero-speed recheck ended)", output)
                self.assertNotIn("Line reacquired", output)
                bits = "".join(str(unconfirmed[name]) for name in order)
                self.assertIn(f"Last zero-speed recheck sample (X1–X4): {bits}", output)
                if bits in ("1111", "0000"):
                    self.assertIn("+1.520s Stop requested", output)

    def test_short_loss_preserves_motion_and_hard_stops_override_hold(self):
        order = follower.DEFAULT_SENSOR_ORDER
        centered = dict(zip(order, (1, 0, 0, 1)))
        white = dict.fromkeys(order, 1)
        _, output = self.run_trial(
            reads=[centered, white, centered], drive_mode="spd", duration=0.1,
            expected_writes=[SPD_STRAIGHT, SPD_STRAIGHT, *SPD_STOP],
        )
        self.assertIn("+0.020s 1111 | Lost line / holding last command", output)
        self.assertIn("+0.040s 1001 | Centered", output)
        self.assertNotIn("zero-speed recheck", output)
        for reads, status, message in (
            ([centered, white], 0, "Test time elapsed"),
            ([centered, white, KeyboardInterrupt()], 0, "Stop signal received"),
            ([centered, white, OSError("GPIO failed")], 1, "GPIO failed"),
        ):
            with self.subTest(message=message):
                result, output = self.run_trial(
                    reads=reads, drive_mode="spd", duration=0.1,
                    expected_writes=[SPD_STRAIGHT, *SPD_STOP],
                )
                self.assertEqual(result, status)
                self.assertIn(message, output)
                self.assertNotIn("zero-speed recheck", output)

    def test_serial_fault_and_stop_failure(self):
        status, output = self.run_trial(reject=True)
        self.assertEqual(status, 1)
        self.assertIn("Command not found", output)
        status, output = self.run_trial(fail_stop=True)
        self.assertEqual(status, 1)
        self.assertIn("cut motor power", output)

    def test_spd_stop_attempts_pwm_even_after_write_failure(self):
        board = MotorBoard("spd")
        board.ser = FakeSerial()
        spd_zero = b"$spd:0,0,0,0#"
        original_write = board.ser.write

        def fail_spd_zero(data):
            written = original_write(data)
            if data == spd_zero:
                raise OSError("simulated SPD write failure")
            return written

        for fail in (False, True):
            with self.subTest(fail=fail), redirect_stdout(io.StringIO()):
                board.ser.writes.clear()
                board.ser.write = fail_spd_zero if fail else original_write
                if fail:
                    with self.assertRaisesRegex(RuntimeError, "simulated SPD write failure"):
                        board.stop()
                else:
                    board.stop()
                self.assertEqual(board.ser.writes, [spd_zero, ZERO, ZERO])

    def test_basic_menu_only_requests_one_short_pulse(self):
        driver = Mock()
        run_basic_test(driver)
        driver.set_speed.assert_called_once_with(150, 150, 150, 150)
        driver.wait.assert_called_once_with(0.5)

    def test_configuration_and_fragmented_reply(self):
        board = MotorBoard()
        board.ser = FakeSerial()
        with redirect_stdout(io.StringIO()):
            board.configure()
        self.assertEqual(board.ser.writes, [b"$mtype:3#"])
        board.ser.setting_reply = b"$mtype:3#OK\r\n"
        with redirect_stdout(io.StringIO()):
            board.configure()
        board.ser.rx = b"fa"
        board.poll_replies()
        board.ser.rx = b"il,Command not found!\r\n"
        with self.assertRaisesRegex(RuntimeError, "Command not found"):
            board.poll_replies()
        board.ser.setting_reply = b""
        with redirect_stdout(io.StringIO()), patch("motor_board.time.sleep"):
            with self.assertRaisesRegex(RuntimeError, "No positive reply"):
                board.configure()

if __name__ == "__main__":
    unittest.main()
