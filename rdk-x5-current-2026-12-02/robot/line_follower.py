#!/usr/bin/env python3

import argparse
import csv
import datetime
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from collections import deque

from motor_board import (
    MotorBoard, interrupt_run, motion_frame, setup_stop_signals, stop_and_close,
)


TRACKING_PINS = {"X1": 15, "X2": 18, "X3": 16, "X4": 11}
DEFAULT_SENSOR_ORDER = tuple(TRACKING_PINS)
BLACK_LEVEL = 0  # Course default; verify with line_sensor_test.py.

# Straight, marker, outer-wheel, and mild/moderate/strong inner-wheel commands.
DRIVE_OUTPUTS = {
    "pwm": (144, 120, 108, 84, 60, 36),
    "spd": (56, 56, 56, 8, 4, 0),
}
MAX_BASE_PWM = 600
CONTROL_HZ = 50.0
COMMAND_REFRESH_INTERVAL = 0.25
STARTUP_PULSE_SPD = 125
STARTUP_PULSE_SECONDS = 0.4
LINE_LOSS_HOLD_SECONDS = 1.0
HEAVY_CORRECTION_MAX_SECONDS = 0.4
LINE_RECHECK_SECONDS = 1.00
LINE_RECHECK_SAMPLES = 3
CORNER_TIMEOUT_SECONDS = 2.5
PWM_CORNER_TIMEOUT_SECONDS = 5.0
CORNER_REVERSE_TIMEOUT_SECONDS = 3.0
CORNER_SEARCH_SPEED_SCALE = 0.75
CORNER_CONFIRM_SAMPLES = 3
CORNER_AMBIGUOUS_HOLD_SECONDS = 0.04
CORNER_EDGE_CONFIRM_SECONDS = 0.10
CORNER_ENTRY_CONFIRM_SECONDS = 0.10
MARKER_EXIT_GUARD_SECONDS = 0.12
PWM_MARKER_CORNER_HOLD_SECONDS = 0.35
RECENTER_SETTLE_SECONDS = 0.24
RECENTER_SETTLE_SPD = 40
SPD_SOFT_CORRECTION_INNER = 32
CORNER_REVERSE_SPD = -8
CORNER_REVERSE_SEARCH_SPD = -32
PWM_CORNER_PIVOT_SECONDS = 3.0
PWM_PIVOT_CROSSING_WINDOW_SECONDS = 0.06
PWM_CORNER_CONFIRM_SECONDS = 0.35
ORDINARY_SIDE_CONFIRM_SECONDS = 0.06
ACUTE_SIDE_CONFIRM_SECONDS = 0.025
CORNER_PIVOT_SPD = 32
CORNER_PIVOT_EXIT_SPD = 24
CORNER_PIVOT_EXIT_SAMPLES = 12
AMBIGUOUS_LINE = "Ambiguous non-adjacent black readings"
TRACKING_STATES = ("Centered", "Left correction", "Right correction")
PID_DERIVATIVE_FILTER_SECONDS = 0.06
PID_INTEGRAL_LIMIT = 0.15

DHT_BINARY_NAME = "dht11_rdk_x5_gpio401_server"
DHT_LOG_FILE_PREFIX = "temperature_points"
MOTION_LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_logs")
MOTION_LOG_FIELDS = (
    "RunID", "elapsed_time", *DEFAULT_SENSOR_ORDER, "state", "line_error",
    "left_target", "right_target", "command_sent", "sent_frame", "event",
    "controller", "Kp", "Ki", "Kd", "drive_mode", "approach_spd", "heavy_correction_spd",
    "line_loss_hold", "startup_spd", "startup_duration", "control_hz", "acute_right_min_turn",
    "acute_right_max_turn",
    "route_start", "route_phase", "route_turns", "route_marker_candidates", "pwm_corner_exit_advance",
    "acute_after_markers", "confirmed_markers",
)
DHT_REQUEST_TIMEOUT_SECONDS = 10.0
DHT_CPU_CORE = 7
DHT_RT_PRIORITY = 50
MARKER_CONFIRM_SECONDS = 0.04
MARKER_CLEAR_SECONDS = 0.10
MARKER_CENTER_RETURN_SECONDS = 0.20
P30_CENTER_RETURN_SECONDS = 0.30
MARKER_TURN_GUARD_SECONDS = 0.40
ACUTE_SHORTCUT_GUARD_SECONDS = 2.0


class LogPersistenceError(RuntimeError):
    """The event log could not be committed; normal operation must stop."""


class DHTPointCollector:
    """Record marker events before requesting asynchronous sensor readings.

    Each event starts as ``pending``. A final status is committed at most once;
    late or duplicate replies cannot replace an already completed event.
    """

    LOG_FIELDS = (
        "RunID", "Detection point", "Trigger time", "Result time",
        "Humidity_%RH", "Temperature_°C", "Status", "Explanation", "Attempts",
    )

    def __init__(self):
        base_dir = os.path.dirname(os.path.abspath(__file__))
        self.run_id = (
            datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            + "_" + uuid.uuid4().hex[:8]
        )
        self.binary_path = os.path.join(base_dir, DHT_BINARY_NAME)
        self.log_path = os.path.join(
            base_dir, f"{DHT_LOG_FILE_PREFIX}_{self.run_id}.csv"
        )
        self.process = None
        self.reader_thread = None
        self.write_lock = threading.Lock()
        self.state_lock = threading.RLock()
        self.records = {}
        self.pending = {}  # point_id -> deadline from time.monotonic()
        self.request_tokens = {}
        self.request_timeout = DHT_REQUEST_TIMEOUT_SECONDS
        self.stopping = False
        self.fatal_error = None
        self.log_prepared = False
        self.output_closed = False

    @staticmethod
    def timestamp():
        return datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")

    def _commit_locked(self, records):
        """Replace the CSV atomically, then publish the new in-memory state.

        The caller holds state_lock. If writing fails, the previous file and
        pending state remain intact; the main control loop receives a fault.
        """
        temporary_path = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", newline="", encoding="utf-8-sig", delete=False,
                prefix=".temperature_points_", suffix=".tmp",
                dir=os.path.dirname(self.log_path),
            ) as csv_file:
                temporary_path = csv_file.name
                writer = csv.DictWriter(csv_file, fieldnames=self.LOG_FIELDS)
                writer.writeheader()
                writer.writerows(records.values())
                csv_file.flush()
                os.fsync(csv_file.fileno())
            # sudo owns the file; students must still be able to read/copy it.
            os.chmod(temporary_path, 0o644)
            os.replace(temporary_path, self.log_path)
            self.records = records
        except Exception as exc:
            self.fatal_error = f"Cannot save event log {self.log_path}: {exc}"
            print(f"\n✗ {self.fatal_error}. Stopping robot operation.", file=sys.stderr, flush=True)
            raise LogPersistenceError(self.fatal_error) from exc
        finally:
            if temporary_path is not None and os.path.exists(temporary_path):
                try:
                    os.unlink(temporary_path)
                except OSError:
                    pass

    def prepare_log(self):
        with self.state_lock:
            if self.log_prepared:
                return
            if os.path.exists(self.log_path):
                self.fatal_error = f"Refusing to overwrite an existing run log: {self.log_path}"
                raise LogPersistenceError(self.fatal_error)
            self._commit_locked({})
            self.log_prepared = True

    def start(self):
        if os.geteuid() != 0:
            raise RuntimeError(
                "Fixed-point temperature and humidity measurement requires root privileges. "
                "Please run this program using 'sudo python3'."
            )
        if not os.path.isfile(self.binary_path):
            raise RuntimeError(
                f"Cannot find the DHT11 acquisition program: {self.binary_path}. "
                "Please compile the C file according to the instructions."
            )
        if not os.access(self.binary_path, os.X_OK):
            raise RuntimeError(f"The DHT11 program is not executable: {self.binary_path}")
        self.prepare_log()
        self.process = subprocess.Popen(
            ["chrt", "-f", str(DHT_RT_PRIORITY), "taskset", "-c",
             str(DHT_CPU_CORE), self.binary_path, "--server"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None,
            text=True, bufsize=1,
        )
        time.sleep(0.15)
        if self.process.poll() is not None:
            raise RuntimeError(
                f"The DHT11 acquisition service failed to start: exit code {self.process.returncode}"
            )
        self.reader_thread = threading.Thread(
            target=self._read_results, name="dht11-result-reader", daemon=True,
        )
        self.reader_thread.start()
        print(f"✓ DHT11 service active: CPU {DHT_CPU_CORE}, real-time priority {DHT_RT_PRIORITY}")
        print(f"✓ RunID: {self.run_id}\n✓ Event log: {self.log_path}")

    def _finish_event(self, point_id, status, message="", humidity="", temperature=""):
        """Commit one terminal state, without discarding pending on failure."""
        point_id = str(point_id)
        with self.state_lock:
            existing = self.records.get(point_id)
            if existing is None or existing["Status"] != "pending":
                return False
            updated = dict(existing)
            updated.update({
                "Result time": self.timestamp(), "Humidity_%RH": humidity,
                "Temperature_°C": temperature, "Status": status, "Explanation": message,
            })
            records = dict(self.records)
            records[point_id] = updated
            self._commit_locked(records)
            self.pending.pop(point_id, None)
            return True

    def _finish_pending(self, status, message):
        with self.state_lock:
            unresolved = [point_id for point_id, row in self.records.items() if row["Status"] == "pending"]
            for point_id in unresolved:
                self._finish_event(point_id, status, message)

    def request(self, point_id, attempt=1):
        """Persist the trigger before writing READ to the subprocess pipe."""
        point_id = str(point_id)
        token = point_id if attempt == 1 else f"{point_id}.{attempt}"
        self.check_health()
        self.prepare_log()
        with self.state_lock:
            previous = self.records.get(point_id)
            if previous is not None and (attempt == 1 or previous["Status"] not in ("sensor_failure", "timeout", "request_failure")):
                raise ValueError(f"Duplicate detection point in this run: {point_id}")
            row = dict.fromkeys(self.LOG_FIELDS, "")
            row.update({
                "RunID": self.run_id, "Detection point": point_id,
                "Trigger time": self.timestamp() if previous is None else previous["Trigger time"],
                "Status": "pending", "Attempts": attempt,
            })
            records = dict(self.records)
            records[point_id] = row
            self._commit_locked(records)
            self.pending[point_id] = time.monotonic() + self.request_timeout
            self.request_tokens[point_id] = token

        with self.write_lock:
            if self.stopping:
                self._finish_event(point_id, "cancelled", "Application is stopping")
                return False
            if (self.output_closed or self.process is None or self.process.poll() is not None
                    or self.process.stdin is None):
                self._finish_event(point_id, "request_failure", "DHT11 service is not running")
                return False
            try:
                self.process.stdin.write(f"READ {token}\n")
                self.process.stdin.flush()
            except (OSError, ValueError) as exc:
                self._finish_event(point_id, "request_failure", f"Cannot send READ: {exc}")
                return False
        print(f"\n📍 Detection point {point_id}: trigger recorded; asynchronous reading requested.", flush=True)
        return True

    def check_health(self):
        """Called by the control loop to surface disk faults and expire requests."""
        with self.state_lock:
            if self.fatal_error is not None:
                raise LogPersistenceError(self.fatal_error)
            now = time.monotonic()
            expired = [point_id for point_id, deadline in self.pending.items() if now >= deadline]
            for point_id in expired:
                self._finish_event(
                    point_id, "timeout", f"No result within {self.request_timeout:.1f} seconds"
                )

    def _handle_result(self, line):
        parts = line.split("\t", 4)
        if len(parts) < 2 or parts[0] != "DHT":
            if line:
                print(f"\n[DHT11] {line}", flush=True)
            return
        token = parts[1]
        point_id = token.split(".", 1)[0]
        with self.state_lock:
            if point_id not in self.pending or self.request_tokens.get(point_id) != token:
                print(f"\n[DHT11] Ignoring late, duplicate or unknown reply for point {point_id}", flush=True)
                return
            if time.monotonic() >= self.pending[point_id]:
                self._finish_event(
                    point_id, "timeout", f"No result within {self.request_timeout:.1f} seconds"
                )
                return
            if len(parts) == 5 and parts[2] == "OK":
                try:
                    humidity, temperature = float(parts[3]), float(parts[4])
                    if not (0 <= humidity <= 100 and math.isfinite(temperature)):
                        raise ValueError("invalid sensor value")
                except ValueError:
                    self._finish_event(point_id, "sensor_failure", f"Invalid sensor result: {line}")
                    return
                if self._finish_event(
                    point_id, "success", humidity=f"{humidity:.1f}", temperature=f"{temperature:.1f}"
                ):
                    print(
                        f"\n🌡 Detection point {point_id}: humidity {humidity:.1f}%RH, "
                        f"temperature {temperature:.1f}°C. Saved", flush=True,
                    )
            else:
                message = parts[3] if len(parts) >= 4 and parts[2] == "ERROR" else f"Invalid sensor result: {line}"
                self._finish_event(point_id, "sensor_failure", message)
                print(f"\n⚠ Detection point {point_id}: sensor_failure: {message}", flush=True)

    def _read_results(self):
        if self.process is None or self.process.stdout is None:
            return
        try:
            for raw_line in self.process.stdout:
                self._handle_result(raw_line.rstrip("\r\n"))
            # Synchronize EOF with request writes, so a broken READ can first
            # receive its more specific request_failure status.
            with self.write_lock:
                self.output_closed = True
                if not self.stopping:
                    self._finish_pending("sensor_failure", "DHT11 service closed its output before returning a result")
        except LogPersistenceError:
            # check_health() raises the stored fault on the next control tick.
            return
        except (OSError, ValueError, UnicodeError) as exc:
            self.output_closed = True
            try:
                if not self.stopping:
                    self._finish_pending("sensor_failure", f"Cannot read DHT11 output: {exc}")
            except LogPersistenceError:
                pass

    def stop(self):
        """Cancel unresolved events before shutting down the sensor service."""
        with self.state_lock:
            self.stopping = True
        persistence_error = None
        try:
            self._finish_pending("cancelled", "Application stopped before receiving a result")
        except LogPersistenceError as exc:
            persistence_error = exc
        try:
            if self.process is not None:
                if self.process.poll() is None and self.process.stdin is not None:
                    try:
                        with self.write_lock:
                            self.process.stdin.write("QUIT\n")
                            self.process.stdin.flush()
                    except (OSError, ValueError):
                        pass
                try:
                    self.process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    self.process.terminate()
                    try:
                        self.process.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        self.process.kill()
                        self.process.wait(timeout=1.0)
                if self.reader_thread is not None and self.reader_thread.is_alive():
                    self.reader_thread.join(timeout=1.0)
                if self.process.stdin is not None:
                    self.process.stdin.close()
                if self.process.stdout is not None:
                    self.process.stdout.close()
                self.process = None
                print("DHT11 acquisition service stopped.")
        finally:
            if persistence_error is not None:
                raise persistence_error


def line_position(active):
    return sum(2 * index - 3 for index in active) / len(active)


def tracking_command(sensors, sensor_order, black_level, drive_mode="pwm", *,
                     corner_boost=False, corner_inner=None, approach_spd=None):
    """Return logical left/right outputs and state for one GPIO snapshot."""
    base, cross, outer, soft_inner, medium_inner, hard_inner = DRIVE_OUTPUTS[drive_mode]
    raw = [sensors[name] for name in sensor_order]
    if any(value not in (0, 1) for value in raw):
        raise ValueError(f"Invalid tracking GPIO state: {sensors}")
    active = [index for index, value in enumerate(raw) if value == black_level]
    if not active:
        return 0, 0, "Lost line"
    if len(active) == 4:
        return cross, cross, "All black / marker"
    if active[-1] - active[0] + 1 != len(active):
        return 0, 0, AMBIGUOUS_LINE

    error = line_position(active)
    if abs(error) <= 0.25:
        return base, base, "Centered"

    corner = corner_boost and len(active) == 3
    distance = abs(error)
    if corner:
        inner = hard_inner if corner_inner is None else corner_inner
    elif distance <= 1.25:
        inner = soft_inner
        if (drive_mode == "spd" and not corner_boost and approach_spd is not None
                and approach_spd > RECENTER_SETTLE_SPD):
            inner = SPD_SOFT_CORRECTION_INNER
    elif distance <= 2.25:
        inner = medium_inner
    else:
        inner = hard_inner
    maneuver = "corner" if corner else "correction"
    if error < 0:
        return inner, outer, f"Left {maneuver}"
    return outer, inner, f"Right {maneuver}"


def wheel_targets(left, right, pwm_base, *, right_pivot=None, left_pivot=None):
    """Apply the rule-based PWM ratios to the calibrated straight outputs."""
    # Replace the unusable hard-correction ratios at their common output path.
    # Both three-black corners and outer-single-black corrections reach here.
    hard = DRIVE_OUTPUTS["pwm"][5]
    outer = DRIVE_OUTPUTS["pwm"][2]
    if right_pivot is not None:
        if (left, right) == (hard, outer):
            return tuple(left_pivot) if left_pivot is not None else tuple(-v for v in right_pivot)
        if (left, right) == (outer, hard):
            return tuple(right_pivot)
    targets = (left, left, right, right)
    if pwm_base is None:
        return targets
    reference = DRIVE_OUTPUTS["pwm"][0]
    return tuple(round(base * target / reference) for base, target in zip(pwm_base, targets))


def limit_approach_speed(left, right, limit):
    fastest = max(left, right)
    if limit is not None and fastest > limit:
        scale = limit / fastest
        return round(left * scale), round(right * scale)
    return left, right


def limit_tracking_speed(left, right, state, approach_spd, heavy_correction_spd):
    if (heavy_correction_spd is not None and min(left, right) == 0 < max(left, right)
            and state.endswith(("Left correction", "Right correction"))):
        return limit_approach_speed(left, right, heavy_correction_spd)
    return limit_approach_speed(left, right, approach_spd)


def corner_pivot_speeds(direction):
    return direction * CORNER_PIVOT_SPD, -direction * CORNER_PIVOT_SPD


class LinePID:
    def __init__(self, gains, base_spd, outer_spd):
        self.kp, self.ki, self.kd = gains
        self.base_spd = base_spd
        self.outer_spd = outer_spd
        self.reset()

    def reset(self):
        self.previous_error = 0.0
        self.previous_time = None
        self.derivative = 0.0
        self.integral = 0.0

    def update(self, sensors, sensor_order, black_level, now):
        active = [index for index, name in enumerate(sensor_order) if sensors[name] == black_level]
        error = line_position(active) / 3
        proportional = self.kp * error
        if self.previous_time is not None and now > self.previous_time:
            dt = now - self.previous_time
            alpha = dt / (PID_DERIVATIVE_FILTER_SECONDS + dt)
            slope = (error - self.previous_error) / dt
            self.derivative += alpha * (slope - self.derivative)
            proposed = max(-PID_INTEGRAL_LIMIT, min(PID_INTEGRAL_LIMIT, self.integral + self.ki * error * dt))
            output = proportional + proposed + self.kd * self.derivative
            if not (output > 1 and proposed > self.integral or output < -1 and proposed < self.integral):
                self.integral = proposed
        self.previous_time = now
        self.previous_error = error

        output = max(-1.0, min(1.0, proportional + self.integral + self.kd * self.derivative))
        outer = round(self.base_spd + abs(output) * (self.outer_spd - self.base_spd))
        inner = round(self.base_spd * (1 - abs(output)))
        return (outer, inner) if output >= 0 else (inner, outer)


class RouteGate:
    """Experimental gate for the supplied route, not physical localization."""

    def __init__(self, start):
        profiles = {"P1": "LLRRLLRRLLRRLL", "P3": "RRLLRRLLRRLL", "P26": "LL"}
        self.expected = tuple(profiles[start])
        self.turns = self.markers = 0
        self.phase = "corners"
        self.black_since = self.clear_since = None
        self.latched = False
        self.pending_exit = None

    def record_exit(self, direction, centered):
        # Route bookkeeping must not change the ordinary motion decision.
        if self.phase != "corners":
            return None
        actual = "R" if direction > 0 else "L"
        if actual != self.expected[self.turns]:
            return "route_unmatched_exit"
        if not centered:
            self.pending_exit = direction
            return "route_crossing_pending"
        self.pending_exit = None
        return self.complete_pivot(direction)

    def check_pivot(self, direction):
        actual = "R" if direction > 0 else "L"
        if self.phase != "corners" or actual != self.expected[self.turns]:
            raise RuntimeError("Route turn sequence mismatch; stop and verify physical position")

    def complete_pivot(self, direction):
        self.check_pivot(direction)
        self.turns += 1
        if self.turns == len(self.expected):
            self.phase = "final_leg_markers"
        return "route_corner_complete"

    def observe(self, all_black, now):
        if self.phase != "final_leg_markers":
            return None
        if all_black:
            self.clear_since = None
            if not self.latched:
                if self.black_since is None:
                    self.black_since = now
                elif now - self.black_since >= MARKER_CONFIRM_SECONDS:
                    self.latched = True
                    self.markers += 1
                    return "route_marker_candidate"
        else:
            self.black_since = None
            if self.latched:
                if self.clear_since is None:
                    self.clear_since = now
                elif now - self.clear_since >= MARKER_CLEAR_SECONDS:
                    self.latched = False
                    if self.markers == 4:
                        self.phase = "acute"
                        return "route_acute_armed"
        return None


class MarkerCountGate:
    def __init__(self, target):
        self.target = target
        self.count = 0
        self.reached_at = None
        self.black_since = None
        self.was_black = False
        self.cleared_at = None
        self.center_returned = False
        self.entry_blocked = False

    def observe(self, all_black, motion_state, now):
        turning = any(label in motion_state for label in (
            " / PWM advance", " / PWM pivot", "PWM corner exit / advance",
        ))
        if turning or all_black:
            self.cleared_at = None
        if all_black and not self.was_black and not turning:
            self.black_since = now
        if not all_black and self.was_black:
            if self.black_since is not None and now - self.black_since >= MARKER_CONFIRM_SECONDS:
                self.cleared_at = now
                self.center_returned = False
            self.black_since = None
        self.was_black = all_black
        if turning:
            self.black_since = self.cleared_at = None
        if self.cleared_at is None:
            return False

        elapsed = now - self.cleared_at
        center_window = (P30_CENTER_RETURN_SECONDS if self.target == 30 and self.count == 29
                         else MARKER_CENTER_RETURN_SECONDS)
        if elapsed <= center_window and motion_state == "Centered":
            self.center_returned = True
        if not self.center_returned and elapsed > center_window:
            self.cleared_at = None
        if self.center_returned and elapsed >= MARKER_TURN_GUARD_SECONDS:
            self.cleared_at = None
            self.count += 1
            if self.count == self.target:
                self.reached_at = now
            return True
        return False

    def allows_entry(self, all_black, now):
        if not all_black:
            self.entry_blocked = False
        elif now < self.reached_at + ACUTE_SHORTCUT_GUARD_SECONDS:
            self.entry_blocked = True
        return all_black and not self.entry_blocked


class RouteMotionLog:
    """Keep the current mutable sample in memory and spool completed samples to disk."""

    def __init__(self):
        self.stream = tempfile.TemporaryFile(mode="w+", encoding="utf-8", newline="")
        self.writer = csv.DictWriter(self.stream, fieldnames=MOTION_LOG_FIELDS)
        self.current = None

    def append(self, row):
        if self.current is not None:
            self.writer.writerow(self.current)
        self.current = row

    def __getitem__(self, index):
        if index != -1 or self.current is None:
            raise IndexError(index)
        return self.current

    def __iter__(self):
        self.stream.seek(0)
        yield from csv.DictReader(self.stream, fieldnames=MOTION_LOG_FIELDS)
        if self.current is not None:
            yield self.current


class LineFollower:
    def __init__(self, sensor_order, black_level, duration, drive_mode="pwm", *,
                 corner_boost=False, corner_reverse=False, approach_spd=None, corner_pivot=False,
                 heavy_correction_spd=None, pid_gains=None, motion_log=False,
                 line_loss_hold=LINE_LOSS_HOLD_SECONDS, startup_pulse=False, pwm_base=None,
                 pwm_corner_search_scale=CORNER_SEARCH_SPEED_SCALE, pwm_corner_pivot=None,
                 pwm_corner_advance=0.0, pwm_left_corner_pivot=None, control_hz=CONTROL_HZ,
                 acute_right_min_turn=None, acute_right_max_turn=PWM_CORNER_PIVOT_SECONDS,
                 route_start=None, pwm_corner_exit_advance=0.0, acute_after_markers=None):
        if not math.isfinite(control_hz) or not 50 <= control_hz <= 200:
            raise ValueError("control_hz must be finite and between 50 and 200")
        self.control_hz = control_hz
        self.acute_right_min_turn = acute_right_min_turn
        self.acute_right_entry_seen = False
        self.acute_right_max_turn = acute_right_max_turn
        self.route_start = route_start
        self.pwm_corner_exit_advance = pwm_corner_exit_advance
        self.route_gate = RouteGate(route_start) if route_start is not None else None
        self.marker_gate = MarkerCountGate(acute_after_markers) if acute_after_markers is not None else None
        self.motor = MotorBoard(drive_mode)
        self.gpio = None
        self.gpio_channels = []
        self.sensor_order = sensor_order
        self.black_level = black_level
        self.sampling = None
        self.paused_seconds = 0.0
        self.acute_advance = None
        self.duration = duration
        self.corner_boost = corner_boost
        self.corner_inner = CORNER_REVERSE_SPD if corner_reverse else None
        self.approach_spd = approach_spd
        self.heavy_correction_spd = heavy_correction_spd
        self.motion_log = motion_log
        self.line_loss_hold = line_loss_hold
        self.startup_pulse = startup_pulse
        self.pwm_base = pwm_base
        self.pwm_corner_search_scale = pwm_corner_search_scale
        self.pwm_corner_pivot = pwm_corner_pivot
        self.pwm_left_corner_pivot = pwm_left_corner_pivot
        self.pwm_corner_advance = pwm_corner_advance
        self.pid = (LinePID(pid_gains, approach_spd, heavy_correction_spd or approach_spd)
                    if pid_gains is not None else None)
        self.corner_pivot = corner_pivot
        # The first-drive trial avoids disk and DHT11 delays in the motion loop.
        self.dht = DHTPointCollector() if duration is None else None
        self.marker_count = 0
        self.marker_black_since = None
        self.marker_clear_since = None
        self.marker_latched = False

    def setup(self):
        import Hobot.GPIO as GPIO

        self.motor.connect()
        self.motor.stop()
        self.motor.configure()

        self.gpio = GPIO
        GPIO.setmode(GPIO.BOARD)
        for name, pin in TRACKING_PINS.items():
            GPIO.setup(pin, GPIO.IN)
            self.gpio_channels.append(pin)
            print(f"{name}: physical pin {pin}")
        if self.dht is not None:
            self.dht.start()

    def read_sensors(self):
        return {name: self.gpio.input(pin) for name, pin in TRACKING_PINS.items()}

    def detect_temperature_marker(
        self,
        sensors,
        now,
    ):
       
        all_black = all(
            value == self.black_level
            for value in sensors.values()
        )

        if all_black:
            self.marker_clear_since = None

            if self.marker_latched:
                return None

            if self.marker_black_since is None:
                self.marker_black_since = now
                return None

            if (
                now - self.marker_black_since
                < MARKER_CONFIRM_SECONDS
            ):
                return None

            self.marker_latched = True
            self.marker_black_since = None
            self.marker_count += 1

            requested = self.dht.request(
                self.marker_count
            )

            if requested:
                return (
                    f"Checkpoint{self.marker_count}，"
                    "Temperature and humidity collection has been triggered."
                )

            return (
                f"check point{self.marker_count}，"
                "Temperature and humidity triggering failed"
            )

        self.marker_black_since = None

        if not self.marker_latched:
            self.marker_clear_since = None
            return None

        if self.marker_clear_since is None:
            self.marker_clear_since = now
            return None

        if (
            now - self.marker_clear_since
            >= MARKER_CLEAR_SECONDS
        ):
            self.marker_latched = False
            self.marker_clear_since = None

        return None

    def motion_now(self):
        """All navigation deadlines and log times use elapsed driving time."""
        return time.monotonic() - self.paused_seconds

    def service_sampling(self, finish=False):
        if self.sampling is None or not self.sampling.requires_stop(finish=finish):
            return False
        stopped_at = time.monotonic()
        try:
            self.motor.stop()
            self.sampling.retry_until_valid()
        finally:
            self.paused_seconds += time.monotonic() - stopped_at
        return True

    def motion_sample(self, rows, started_at, sensors):
        row = dict(sensors, elapsed_time=self.motion_now() - started_at,
                   state="GPIO sample", command_sent=0)
        if all(value in (0, 1) for value in sensors.values()):
            active = [
                index for index, name in enumerate(self.sensor_order)
                if sensors[name] == self.black_level
            ]
            if 0 < len(active) < 4 and active[-1] - active[0] + 1 == len(active):
                row["line_error"] = line_position(active) / 3
        rows.append(row)
        return row

    def save_motion_log(self, rows):
        run_id = uuid.uuid4().hex
        metadata = dict(
            RunID=run_id, controller="PID" if self.pid is not None else "rule",
            drive_mode=self.motor.mode.upper(), approach_spd=self.approach_spd,
            heavy_correction_spd=self.heavy_correction_spd, line_loss_hold=self.line_loss_hold,
            control_hz=self.control_hz,
            acute_right_min_turn=self.acute_right_min_turn,
            acute_right_max_turn=self.acute_right_max_turn if self.acute_right_min_turn is not None else None,
            route_start=self.route_start, pwm_corner_exit_advance=self.pwm_corner_exit_advance,
            acute_after_markers=self.marker_gate.target if self.marker_gate is not None else None,
        )
        if self.pid is not None:
            metadata.update(Kp=self.pid.kp, Ki=self.pid.ki, Kd=self.pid.kd)
        if self.startup_pulse:
            metadata.update(startup_spd=STARTUP_PULSE_SPD, startup_duration=STARTUP_PULSE_SECONDS)
        os.makedirs(MOTION_LOG_DIR, exist_ok=True)
        path = os.path.join(MOTION_LOG_DIR, f"motion_{run_id}.csv")
        with open(path, "x", newline="", encoding="utf-8") as output:
            writer = csv.DictWriter(output, fieldnames=MOTION_LOG_FIELDS)
            writer.writeheader()
            writer.writerows(dict(row, **metadata) for row in rows)
        print(f"Motion log: {path}", flush=True)

    def recheck_line(self, deadline, period, motion_rows=None, started_at=None, *, verify_end=False):
        """Find a stable, unambiguous line with the motor outputs at zero."""
        full_window = self.motion_now() + LINE_RECHECK_SECONDS
        until = min(deadline, full_window)
        white_throughout = verify_end
        previous = None
        sensors = None
        count = 0
        while self.motion_now() < until:
            self.service_sampling()
            self.motor.poll_replies()
            sensors = self.read_sensors()
            if motion_rows is not None:
                self.motion_sample(motion_rows, started_at, sensors).update(
                    state="Lost line / zero-speed recheck", left_target=0, right_target=0,
                    event="line_recheck",
                )
            decision = tracking_command(
                sensors, self.sensor_order, self.black_level, self.motor.mode,
                corner_boost=self.corner_boost,
                approach_spd=self.approach_spd,
            )
            left, right, state = decision
            if state != "Lost line":
                white_throughout = False
            if left == right == 0 and state != "Lost line":
                return None, sensors
            if (left or right) and state != "All black / marker":
                count = count + 1 if sensors == previous else 1
                previous = sensors
                if count >= self.confirmation_samples(LINE_RECHECK_SAMPLES) and self.motion_now() < until:
                    return decision, sensors
            else:
                previous = None
                count = 0
            time.sleep(max(0.0, min(period, until - self.motion_now())))
        if white_throughout and sensors is not None and until == full_window:
            return (0, 0, "End of black line"), sensors
        return None, sensors

    def confirmation_samples(self, count):
        # Preserve the first-to-last sample span of the original 50 Hz checks.
        return 1 + math.ceil((count - 1) * self.control_hz / CONTROL_HZ)

    def pwm_pivot_targets(self, direction):
        if direction < 0 and self.pwm_left_corner_pivot is not None:
            return tuple(self.pwm_left_corner_pivot)
        return tuple(direction * pwm for pwm in self.pwm_corner_pivot)

    def run(self):
        setup_stop_signals(interrupt_run)
        status = 0
        period = 1.0 / self.control_hz
        last_speeds = None
        last_side_targets = None
        last_send = 0.0
        last_snapshot = None
        motion_trace = deque(maxlen=12)
        motion_rows = [] if self.motion_log else None
        if self.motion_log and self.duration == math.inf:
            motion_rows = RouteMotionLog()
        p30_restart_until = 0.0
        started_at = None
        lost_since = None
        recheck_used = False
        p34_triggered = False
        p34_saved = False
        recheck_sample = None
        corner_direction = 0
        ordinary_turns_by_marker = {}
        corner_until = None
        pwm_pivot_active = False
        pwm_pivot_entry_side_at = None
        acute_right_pending = (
            self.acute_right_min_turn is not None and self.route_gate is None and self.marker_gate is None
        )
        acute_entry_black_since = None
        pivot_exit_after = 0.0
        pwm_advance_until = None
        pwm_exit_advance_until = 0.0
        strong_pwm_until = None
        strong_pwm_direction = 0
        pwm_corner_all_black_seen = False
        pwm_corner_side_since = None
        pwm_corner_side_edge = None
        centered_samples = 0
        pivot_exit_seen = False
        confirm_samples = self.confirmation_samples(CORNER_CONFIRM_SAMPLES)
        exit_samples = (self.confirmation_samples(CORNER_PIVOT_EXIT_SAMPLES)
                        if self.corner_pivot else confirm_samples)
        opposite_samples = 0
        ambiguous_since = None
        edge_state = None
        edge_since = None
        marker_exit_until = 0.0
        marker_exit_speeds = None
        marker_corner = None
        marker_corner_until = 0.0
        heavy_correction_seen = False
        heavy_correction_until = math.inf
        recenter_until = 0.0
        settle_after_correction = (
            self.pid is None and not self.corner_boost and self.approach_spd is not None
            and self.approach_spd > RECENTER_SETTLE_SPD
        )
        corner_candidate = None
        corner_candidate_since = None
        stop_reason = "Run ended"
        print(f"Sensor order L->R: {self.sensor_order}; black GPIO: {self.black_level}; "
              f"motor mode: {self.motor.mode.upper()}", flush=True)
        if self.pid is not None:
            print(f"Line PID: Kp={self.pid.kp:g} Ki={self.pid.ki:g} Kd={self.pid.kd:g}; "
                  f"straight SPD={self.pid.base_spd}; outer SPD cap={self.pid.outer_spd}", flush=True)

        try:
            self.setup()
            started_at = next_tick = self.motion_now()
            deadline = next_tick + self.duration if self.duration is not None else math.inf
            startup_until = started_at + STARTUP_PULSE_SECONDS if self.startup_pulse else None
            startup_active = self.startup_pulse
            while self.motion_now() < deadline:
                if self.service_sampling():
                    last_send = -math.inf  # Send a fresh command after reading the sensors.
                    if self.sampling.point == 30 and acute_right_pending and not self.acute_right_entry_seen:
                        p30_restart_until = self.motion_now() + 0.20
                        print("P30 saved: restarting forward toward the apex", flush=True)
                if p34_triggered and not p34_saved and self.sampling.pending is None:
                    if not self.sampling.all_points_saved():
                        raise RuntimeError("P34 reached with incomplete sampling records")
                    p34_saved = True
                    print("P01-P34 saved: following the remaining black line", flush=True)
                self.motor.poll_replies()
                sensors = self.read_sensors()
                row = None
                if motion_rows is not None:
                    row = self.motion_sample(motion_rows, started_at, sensors)
                left, right, state = tracking_command(
                    sensors, self.sensor_order, self.black_level, self.motor.mode,
                    corner_boost=self.corner_boost,
                    corner_inner=self.corner_inner,
                    approach_spd=self.approach_spd,
                )
                now = self.motion_now()
                motion_deadline = deadline
                corner_searching = False
                acute_right_completed = False
                acute_entry_armed = False
                route_event = None
                all_black = state == "All black / marker"
                if self.route_gate is not None:
                    if (self.route_gate.pending_exit is not None and state == "Centered"
                            and not pwm_pivot_active and pwm_advance_until is None):
                        direction = self.route_gate.pending_exit
                        route_event = self.route_gate.record_exit(direction, True)
                    observed_event = self.route_gate.observe(state == "All black / marker", now)
                    route_event = observed_event or route_event
                    if route_event == "route_acute_armed":
                        acute_right_pending = True
                        self.acute_right_entry_seen = False
                        acute_entry_black_since = None
                        corner_direction = 0
                        centered_samples = opposite_samples = 0
                        marker_corner = None
                        pwm_corner_side_since = None
                if acute_right_pending and not self.acute_right_entry_seen:
                    entry_black = all_black
                    if self.marker_gate is not None:
                        entry_black = self.marker_gate.allows_entry(all_black, now)
                    if all_black:
                        left = right = DRIVE_OUTPUTS["pwm"][0]
                    if entry_black:
                        if acute_entry_black_since is None:
                            acute_entry_black_since = now
                        elif now - acute_entry_black_since >= MARKER_CONFIRM_SECONDS:
                            self.acute_right_entry_seen = True
                            acute_entry_armed = True
                    else:
                        acute_entry_black_since = None
                        # Follow the incoming straight normally, without
                        # latching a corner before the local apex entry.
                        state = state.replace("corner", "correction")
                if now >= heavy_correction_until:
                    stop_reason = "Heavy correction timed out (0.4 s)"
                    if row is not None:
                        row.update(state=stop_reason, event="heavy_correction_timeout")
                    break
                if row is not None:
                    row.update(state=state)
                    if state == "Lost line":
                        row["event"] = "line_lost"
                # A high startup target must never become the line-loss hold target.
                if startup_active:
                    if state != "Centered":
                        stop_reason = f"Startup stopped: {state}"
                        if row is not None:
                            row.update(state=stop_reason, event="startup_aborted")
                        break
                    startup_active = now < startup_until
                if state == AMBIGUOUS_LINE:
                    pwm_corner_side_since = None
                    bits = "".join(str(sensors[name]) for name in DEFAULT_SENSOR_ORDER)
                    if corner_direction and last_speeds is not None:
                        centered_samples = opposite_samples = 0
                        self.marker_black_since = None
                        if ambiguous_since is None:
                            ambiguous_since = now
                            if self.duration is not None:
                                motion_trace.append((
                                    now - started_at, bits, "Corner / rechecking ambiguous readings",
                                    *last_side_targets,
                                ))
                        until = min(deadline, corner_until, ambiguous_since + CORNER_AMBIGUOUS_HOLD_SECONDS)
                        if now < until:
                            if row is not None:
                                row.update(state="Corner / rechecking ambiguous readings",
                                           left_target=last_side_targets[0], right_target=last_side_targets[1],
                                           event="corner")
                            next_tick = max(next_tick + period, now)
                            time.sleep(max(0.0, min(next_tick, until) - self.motion_now()))
                            continue
                    stop_reason = f"{AMBIGUOUS_LINE} (X1-X4: {bits})"
                    break
                ambiguous_since = None
                pwm_line_crossed = False
                if corner_direction and pwm_advance_until is None:
                    # An armed acute entry must reach its pivot before any
                    # centered sample can release the maneuver.
                    exit_allowed = (
                        (not pwm_pivot_active or now >= pivot_exit_after)
                        and not (acute_right_pending and self.acute_right_entry_seen
                                 and not pwm_pivot_active)
                    )
                    if pwm_pivot_active and exit_allowed:
                        if state == "Lost line":
                            pwm_pivot_entry_side_at = None
                        elif state != "All black / marker":
                            active = [i for i, name in enumerate(self.sensor_order)
                                      if sensors[name] == self.black_level]
                            directed_position = line_position(active) * corner_direction
                            if directed_position > 0:
                                pwm_pivot_entry_side_at = now
                            elif (directed_position < 0 and pwm_pivot_entry_side_at is not None
                                  and now - pwm_pivot_entry_side_at <= PWM_PIVOT_CROSSING_WINDOW_SECONDS):
                                pwm_line_crossed = True
                    centered_samples = centered_samples + 1 if state == "Centered" else 0
                    if self.corner_pivot and centered_samples:
                        pivot_exit_seen = True
                    opposite = (left - right) * corner_direction < 0
                    opposite_samples = opposite_samples + 1 if opposite else 0
                    # A moving PWM pivot can cross center in a single sample.
                    # Hand control back to tracking immediately on that sample.
                    if exit_allowed and (pwm_line_crossed or centered_samples >= (1 if pwm_pivot_active else exit_samples)):
                        if pwm_pivot_active and not acute_right_pending:
                            if self.marker_gate is not None:
                                marker = self.marker_gate.count
                                ordinary_turns_by_marker[marker] = ordinary_turns_by_marker.get(marker, 0) + 1
                            pwm_exit_advance_until = now + self.pwm_corner_exit_advance
                        if (pwm_pivot_active and self.route_gate is not None and not acute_right_pending
                                and self.route_gate.phase != "complete"):
                            route_event = self.route_gate.record_exit(corner_direction, state == "Centered")
                        if pwm_pivot_active and acute_right_pending:
                            acute_right_pending = False
                            acute_right_completed = True
                            if self.route_gate is not None:
                                self.route_gate.phase = "complete"
                        corner_direction = 0
                        pwm_pivot_active = False
                        pwm_pivot_entry_side_at = None
                        if pwm_line_crossed:
                            # Resume ordinary correction rather than immediately
                            # arm another corner on this crossing sample.
                            state = state.replace("corner", "correction")
                    elif now >= corner_until:
                        stop_reason = "Corner timed out"
                        if row is not None:
                            row.update(state=stop_reason, event="corner_timeout")
                        break
                    elif (opposite_samples >= confirm_samples
                          and not pivot_exit_seen and not pwm_pivot_active and not acute_right_pending):
                        corner_direction = -corner_direction
                        opposite_samples = 0
                exit_advancing = now < pwm_exit_advance_until and not acute_right_pending
                if exit_advancing:
                    # Explicit short release from the junction, then return to
                    # ordinary feedback correction. Do not demand one-shot alignment.
                    left = right = DRIVE_OUTPUTS["pwm"][0]
                    state = "PWM corner exit / advance"
                    marker_corner = None
                    marker_exit_until = 0.0
                    marker_exit_speeds = None
                    lost_since = None
                if not corner_direction and (self.corner_boost or self.approach_spd is not None):
                    if state == "All black / marker":
                        marker_corner = None
                        if last_snapshot is None or last_snapshot[1] != state:
                            marker_exit_speeds = None
                            if (not self.corner_boost and lost_since is None and last_snapshot is not None
                                    and last_snapshot[1] in ("Left correction", "Right correction")):
                                entry_left, entry_right = last_side_targets
                                midpoint = (entry_left + entry_right) // 2
                                marker_exit_speeds = max(entry_left, midpoint), max(entry_right, midpoint)
                        marker_exit_until = now + MARKER_EXIT_GUARD_SECONDS
                    elif state == "Centered":
                        marker_corner = None
                        marker_exit_until = 0.0
                        marker_exit_speeds = None
                    elif now < marker_exit_until and (
                        state in ("Left corner", "Right corner")
                        or (not self.corner_boost and state in ("Left correction", "Right correction"))
                    ):
                        if self.pwm_corner_pivot is not None:
                            marker_corner = state
                            marker_corner_until = now + PWM_MARKER_CORNER_HOLD_SECONDS
                        if marker_exit_speeds is None:
                            left = right = DRIVE_OUTPUTS[self.motor.mode][1]
                            state = "Marker exit / straight"
                        else:
                            left, right = marker_exit_speeds
                            state = "Marker exit / keeping entry correction"
                if (self.approach_spd is not None and not corner_direction and last_speeds is not None
                        and state in ("Left corner", "Right corner")):
                    if state != corner_candidate:
                        corner_candidate = state
                        corner_candidate_since = now
                    if now < corner_candidate_since + CORNER_ENTRY_CONFIRM_SECONDS:
                        left = right = DRIVE_OUTPUTS[self.motor.mode][0]
                        state = "Corner candidate / straight"
                else:
                    corner_candidate = None
                    corner_candidate_since = None
                edge_only = (
                    self.corner_boost
                    and self.approach_spd is not None
                    and not corner_direction
                    and now >= marker_exit_until
                    and state in ("Left correction", "Right correction")
                    and sum(value == self.black_level for value in sensors.values()) == 1
                    and (sensors[self.sensor_order[0]] == self.black_level
                         or sensors[self.sensor_order[-1]] == self.black_level)
                )
                if edge_only:
                    if edge_state != state:
                        edge_state = state
                        if lost_since is None and last_snapshot is not None and last_snapshot[1] == state:
                            edge_since = now
                        else:
                            edge_since = None
                    if edge_since is not None and now >= edge_since + CORNER_EDGE_CONFIRM_SECONDS:
                        state = "Right corner" if left > right else "Left corner"
                else:
                    edge_state = None
                    edge_since = None
                if acute_right_pending and self.acute_right_entry_seen and state == "Left corner":
                    left, right = DRIVE_OUTPUTS["pwm"][2], DRIVE_OUTPUTS["pwm"][5]
                    state = "Right corner"
                turn = state
                if marker_corner is not None:
                    edge_index = -1 if marker_corner == "Right corner" else 0
                    if (now >= marker_corner_until
                            or (state != "Lost line"
                                and sensors[self.sensor_order[edge_index]] != self.black_level)):
                        marker_corner = None
                if state == "Lost line" and marker_corner is not None:
                    previous_sensors, previous_state = last_snapshot
                    right_edge = marker_corner == "Right corner"
                    edge = self.sensor_order[-1 if right_edge else 0]
                    expected_state = "Right correction" if right_edge else "Left correction"
                    if (previous_state == expected_state and previous_sensors[edge] == self.black_level
                            and previous_sensors[self.sensor_order[0 if right_edge else -1]] != self.black_level
                            and sum(value == self.black_level for value in previous_sensors.values()) in (1, 2)):
                        turn = marker_corner
                    marker_corner = None
                if not corner_direction and turn in ("Right corner", "Left corner"):
                    corner_direction = 1 if turn == "Right corner" else -1
                    if acute_right_pending:
                        corner_direction = 1
                    if self.motor.mode == "pwm":
                        corner_timeout = PWM_CORNER_TIMEOUT_SECONDS
                    elif self.corner_inner is not None:
                        corner_timeout = CORNER_REVERSE_TIMEOUT_SECONDS
                    else:
                        corner_timeout = CORNER_TIMEOUT_SECONDS
                    corner_until = now + corner_timeout
                    # The isolated entry gate may see all-black before this
                    # corner is created; retain that evidence across the handoff.
                    pwm_corner_all_black_seen = acute_right_pending and self.acute_right_entry_seen
                    pwm_corner_side_since = None
                    centered_samples = 0
                    opposite_samples = 0
                    pivot_exit_seen = False
                if corner_direction:
                    corner_searching = state == "Lost line"
                    if (self.pwm_corner_pivot is not None and not pwm_pivot_active
                            and pwm_advance_until is None):
                        if state == "All black / marker":
                            pwm_corner_all_black_seen = True
                        # A corner can hold the same three sensors on black without losing the line.
                        matching_corner = "Right corner" if corner_direction > 0 else "Left corner"
                        matching_side = (
                            state == matching_corner
                            or (pwm_corner_all_black_seen
                                and state in ("Left corner", "Right corner"))
                        )
                        ordinary_count = self.marker_gate.count if self.marker_gate is not None else None
                        ordinary_corner_section = (
                            self.marker_gate is None
                            or (ordinary_count in (2, 6, 10, 14, 18, 22, 26)
                                and ordinary_turns_by_marker.get(ordinary_count, 0) < 2)
                        )
                        if not acute_right_pending and ordinary_corner_section and self.marker_gate is not None:
                            expected_corner = ("Left corner" if ordinary_count in (2, 10, 18, 26)
                                               else "Right corner")
                            matching_side = state == expected_corner
                        if acute_right_pending and state in ("Left correction", "Right correction"):
                            # Keep the apex-entry timer across three-to-two
                            # adjacent black sensors, provided an outer edge remains black.
                            matching_side = any(sensors[self.sensor_order[i]] == self.black_level
                                                for i in (0, -1))
                        if pwm_corner_all_black_seen and matching_side:
                            edge = (0 if sensors[self.sensor_order[0]] == self.black_level else -1)
                            if (pwm_corner_side_since is None
                                    or edge != pwm_corner_side_edge):
                                pwm_corner_side_since = now
                            pwm_corner_side_edge = edge
                        else:
                            pwm_corner_side_since = None
                            pwm_corner_side_edge = None
                        # On this route ordinary U-shaped pairs of corners
                        # follow P02/P06/.../P26. Keep the original guard at
                        # other sampling bars so their edges cannot arm a pivot.
                        confirm_seconds = (
                            ACUTE_SIDE_CONFIRM_SECONDS if acute_right_pending
                            else ORDINARY_SIDE_CONFIRM_SECONDS if ordinary_corner_section
                            else PWM_CORNER_CONFIRM_SECONDS
                        )
                        side_confirmed = (pwm_corner_side_since is not None
                                          and now >= pwm_corner_side_since + confirm_seconds)
                        if corner_searching or side_confirmed:
                            if side_confirmed and not acute_right_pending:
                                # Use the stable side after the black crossing,
                                # rather than a correction latched before it.
                                corner_direction = -1 if pwm_corner_side_edge == 0 else 1
                                centered_samples = opposite_samples = 0
                            if self.route_gate is not None:
                                # A new maneuver supersedes an unconfirmed prior
                                # crossing. Never block ordinary recovery on counts.
                                self.route_gate.pending_exit = None
                            advance = (self.acute_advance if acute_right_pending and self.acute_advance is not None
                                       else self.pwm_corner_advance)
                            pwm_advance_until = now + advance
                    if pwm_advance_until is not None and now >= pwm_advance_until and now < corner_until:
                        pwm_advance_until = None
                        pwm_pivot_active = True
                        pwm_pivot_entry_side_at = None
                        centered_samples = opposite_samples = 0
                        corner_until = now + (self.acute_right_max_turn if acute_right_pending
                                              else PWM_CORNER_PIVOT_SECONDS)
                        pivot_exit_after = (now + self.acute_right_min_turn
                                            if acute_right_pending else now)
                    motion_deadline = min(deadline, corner_until)
                    if corner_searching and lost_since is None:
                        lost_since = now
                    corner_all_black = state == "All black / marker"
                    if corner_searching or opposite_samples or corner_all_black:
                        outer = DRIVE_OUTPUTS[self.motor.mode][2]
                        inner = 0
                        if self.corner_inner is not None:
                            if corner_searching:
                                inner = CORNER_REVERSE_SEARCH_SPD
                            elif corner_all_black:
                                inner = self.corner_inner
                        if corner_all_black:
                            action = "/ all black"
                        else:
                            scale = CORNER_SEARCH_SPEED_SCALE
                            if corner_searching and self.motor.mode == "pwm":
                                scale = self.pwm_corner_search_scale
                            outer = round(outer * scale)
                            if corner_searching:
                                action = "search"
                            elif pivot_exit_seen:
                                action = "/ holding direction at exit"
                            else:
                                action = "/ confirming opposite"
                        if corner_direction > 0:
                            left, right, state = outer, inner, f"Right corner {action}"
                        else:
                            left, right, state = inner, outer, f"Left corner {action}"
                    elif self.corner_inner is not None:
                        if corner_direction > 0 and left > 0 and right == 0:
                            right = self.corner_inner
                        elif corner_direction < 0 and right > 0 and left == 0:
                            left = self.corner_inner
                    if (corner_all_black and self.pwm_corner_pivot is not None
                            and not pwm_pivot_active and pwm_advance_until is None):
                        # A transverse mark can arrive while a corner is latched.
                        # Keep both sides moving until its exit reveals the line.
                        left = right = DRIVE_OUTPUTS["pwm"][0]
                        state = "All black / PWM corner straight"
                    if pwm_advance_until is not None:
                        left = right = DRIVE_OUTPUTS["pwm"][0]
                        turn = "Right" if corner_direction > 0 else "Left"
                        state = f"{turn} corner / PWM advance"
                    elif pwm_pivot_active:
                        pivot_targets = self.pwm_pivot_targets(corner_direction)
                        left, right = pivot_targets[0], pivot_targets[2]
                        turn = "Right" if corner_direction > 0 else "Left"
                        state = f"{turn} corner / PWM pivot"
                        if acute_right_pending:
                            phase = "timed turn" if now < pivot_exit_after else "line search"
                            state = f"Right corner / PWM pivot / acute {phase}"
                    if self.corner_pivot and left != right:
                        left, right = corner_pivot_speeds(corner_direction)
                        state = f"{state} / pivot"

                if settle_after_correction:
                    if state == "Centered":
                        if heavy_correction_seen:
                            recenter_until = now + RECENTER_SETTLE_SECONDS
                            heavy_correction_seen = False
                        if now < recenter_until:
                            left = right = RECENTER_SETTLE_SPD
                            state = "Centered / settling after correction"
                    else:
                        recenter_until = 0.0
                        if state in ("Left correction", "Right correction"):
                            heavy_correction_seen = heavy_correction_seen or min(left, right) == 0
                        else:
                            heavy_correction_seen = False

                if self.pid is not None and state not in TRACKING_STATES:
                    self.pid.reset()

                if state == "Lost line" and last_speeds is not None:
                    if lost_since is None:
                        lost_since = now
                        if self.duration is not None:
                            bits = "".join(str(sensors[name]) for name in DEFAULT_SENSOR_ORDER)
                            motion_trace.append((
                                now - started_at, bits, "Lost line / holding last command",
                                *last_side_targets,
                            ))
                    self.marker_black_since = None
                    hold_until = lost_since + self.line_loss_hold
                    if now < hold_until:
                        if row is not None:
                            row.update(state="Lost line / holding last command",
                                       left_target=last_side_targets[0], right_target=last_side_targets[1])
                        next_tick = max(next_tick + period, now)
                        time.sleep(max(0.0, min(next_tick, deadline, hold_until,
                                                heavy_correction_until) - self.motion_now()))
                        continue

                if left == right == 0:
                    stop_reason = state
                    if row is not None:
                        row.update(left_target=0, right_target=0)
                    if state != "Lost line" or last_speeds is None or (recheck_used and not p34_triggered):
                        break
                    recheck_used = True
                    heavy_correction_until = math.inf
                    if self.duration is not None:
                        bits = "".join(str(sensors[name]) for name in DEFAULT_SENSOR_ORDER)
                        motion_trace.append((
                            self.motion_now() - started_at, bits, "Lost line / zero-speed recheck", 0, 0,
                        ))
                    if row is not None:
                        row.update(state="Lost line / zero-speed recheck", event="recheck_stop_requested",
                                   command_sent=None)
                    self.motor.stop()
                    if row is not None:
                        row["command_sent"] = 1
                    recovered, recheck_sample = self.recheck_line(
                        deadline, period, motion_rows, started_at, verify_end=p34_triggered)
                    if recovered is not None and recovered[2] == "End of black line":
                        self.service_sampling(finish=True)
                        if not self.sampling.all_points_saved():
                            raise RuntimeError("End of track with incomplete sampling records")
                        stop_reason = "Route complete: end of black line after P34"
                        break
                    if recovered is None:
                        stop_reason = "Lost line (zero-speed recheck ended)"
                        break
                    sensors = recheck_sample
                    left, right, state = recovered
                    state = f"Line reacquired / {state}"
                    if row is not None:
                        row = motion_rows[-1]
                        row.update(state=state, event="line_reacquired")
                    self.motor.poll_replies()
                    last_speeds = None  # Always resend after the zero-speed pause.
                    next_tick = self.motion_now()

                line_returned = lost_since is not None and not corner_searching and pwm_advance_until is None
                if not corner_searching:
                    lost_since = None
                now = self.motion_now()
                if self.dht is not None:
                    self.dht.check_health()
                    marker_state = self.detect_temperature_marker(sensors, now)
                    if marker_state:
                        print(marker_state, flush=True)

                now = self.motion_now()
                if now >= heavy_correction_until:
                    stop_reason = "Heavy correction timed out (0.4 s)"
                    if row is not None:
                        row.update(state=stop_reason, event="heavy_correction_timeout")
                    break
                if now >= motion_deadline:
                    if row is not None:
                        row.update(state=state)
                    if now >= deadline:
                        stop_reason = "Test time elapsed"
                    else:
                        stop_reason = "Corner timed out"
                    break
                if startup_active and now >= startup_until:
                    startup_active = False
                if startup_active:
                    left = right = STARTUP_PULSE_SPD
                    state = "Centered / startup pulse"
                    motion_deadline = min(motion_deadline, startup_until)
                elif self.pid is not None and state.removeprefix("Line reacquired / ") in TRACKING_STATES:
                    left, right = self.pid.update(sensors, self.sensor_order, self.black_level, now)
                elif not corner_direction or state == "Centered":
                    left, right = limit_tracking_speed(
                        left, right, state, self.approach_spd, self.heavy_correction_spd,
                    )
                    if self.corner_pivot and corner_direction:
                        left, right = limit_approach_speed(left, right, CORNER_PIVOT_EXIT_SPD)
                        state = "Centered / checking corner exit"
                if (self.sampling is not None and self.marker_gate is not None
                        and self.marker_gate.reached_at is not None and acute_right_pending
                        and not self.acute_right_entry_seen and not corner_direction
                        and state in TRACKING_STATES):
                    base = DRIVE_OUTPUTS["pwm"][0]
                    if now < p30_restart_until:
                        left = right = base
                        state = "P30 / forward restart"
                    elif left != right:
                        # Forward-biased steering on the approach: keep the outer
                        # side at straight PWM and avoid the stalled 108/36 pair.
                        inner = max(DRIVE_OUTPUTS["pwm"][2], base - abs(left - right))
                        left, right = (base, inner) if left > right else (inner, base)
                strong_pwm_direction_now = 0
                if pwm_pivot_active:
                    speeds = self.pwm_pivot_targets(corner_direction)
                else:
                    right_pivot = self.pwm_corner_pivot if not acute_right_pending else None
                    speeds = wheel_targets(left, right, self.pwm_base,
                                           right_pivot=right_pivot, left_pivot=self.pwm_left_corner_pivot)
                    hard, outer = DRIVE_OUTPUTS["pwm"][5], DRIVE_OUTPUTS["pwm"][2]
                    if right_pivot is not None and (left, right) in ((hard, outer), (outer, hard)):
                        strong_pwm_direction_now = 1 if left > right else -1
                        if strong_pwm_until is None or strong_pwm_direction_now != strong_pwm_direction:
                            strong_pwm_until = now + PWM_CORNER_PIVOT_SECONDS
                        if now >= strong_pwm_until:
                            stop_reason = "Calibrated strong correction timed out"
                            if row is not None:
                                row.update(state=stop_reason, event="strong_correction_timeout",
                                           left_target=0, right_target=0)
                            break
                        left, right = speeds[0], speeds[2]
                        state += " / calibrated strong correction"
                        motion_deadline = min(motion_deadline, strong_pwm_until)
                strong_pwm_direction = strong_pwm_direction_now
                if not strong_pwm_direction_now:
                    strong_pwm_until = None
                if (not corner_direction and min(left, right) == 0 < max(left, right)
                        and state.endswith(("Left correction", "Right correction"))):
                    if heavy_correction_until == math.inf or (left == 0) != (last_side_targets[0] == 0):
                        heavy_correction_until = now + HEAVY_CORRECTION_MAX_SECONDS
                else:
                    heavy_correction_until = math.inf
                marker_event = None
                if self.marker_gate is not None and self.marker_gate.reached_at is None:
                    if self.marker_gate.observe(all_black, state, now):
                        marker_event = "marker_confirmed"
                        if self.marker_gate.reached_at is not None and self.acute_right_min_turn is not None:
                            marker_event = "marker_acute_armed"
                            acute_right_pending = True
                            self.acute_right_entry_seen = False
                            acute_entry_black_since = None
                            corner_direction = 0
                            centered_samples = opposite_samples = 0
                            marker_corner = None
                            pwm_corner_side_since = None
                        print(f"Marker gate: {marker_event}; "
                              f"markers={self.marker_gate.count}/{self.marker_gate.target}", flush=True)
                if row is not None:
                    row.update(state=state, left_target=left, right_target=right)
                    if self.marker_gate is not None:
                        row["confirmed_markers"] = self.marker_gate.count
                    if self.route_gate is not None:
                        row.update(route_phase=self.route_gate.phase, route_turns=self.route_gate.turns,
                                   route_marker_candidates=self.route_gate.markers)
                    if acute_right_completed:
                        row["event"] = "acute_right_completed"
                    elif acute_entry_armed:
                        row["event"] = "acute_right_entry_armed"
                    elif route_event is not None:
                        row["event"] = route_event
                    elif marker_event is not None:
                        row["event"] = marker_event
                    elif strong_pwm_direction_now:
                        row["event"] = "calibrated_strong_correction"
                    elif exit_advancing:
                        row["event"] = "pwm_corner_exit_advance"
                    elif startup_active:
                        row["event"] = "startup_pulse"
                    elif pwm_line_crossed:
                        row["event"] = "pwm_corner_line_crossed"
                    elif line_returned:
                        row["event"] = "line_reacquired"
                    elif "corner" in state.lower() and not corner_searching:
                        row["event"] = "corner"
                if route_event is not None:
                    print(f"Route gate: {route_event}; turns={self.route_gate.turns}/"
                          f"{len(self.route_gate.expected)}; final-leg markers={self.route_gate.markers}/4", flush=True)
                command_changed = speeds != last_speeds or line_returned
                if command_changed or (not startup_active and now - last_send >= COMMAND_REFRESH_INTERVAL):
                    self.motor.drive(speeds)
                    if row is not None:
                        row.update(command_sent=1, sent_frame=motion_frame(self.motor.mode, speeds))
                    last_speeds, last_send = speeds, now
                    last_side_targets = (left, right)
                if self.sampling is not None and row is not None:
                    point = self.sampling.points.observe(row)
                    if point is not None:
                        if self.service_sampling(finish=True):
                            last_send = -math.inf
                        self.sampling.begin(point)
                        if point == 34:
                            p34_triggered = True
                state_changed = last_snapshot is None or state != last_snapshot[1]
                if self.duration is not None and (command_changed or state_changed):
                    bits = "".join(str(sensors[name]) for name in DEFAULT_SENSOR_ORDER)
                    motion_trace.append((self.motion_now() - started_at, bits, state, left, right))

                snapshot = (sensors, state)
                if self.duration is None and snapshot != last_snapshot:
                    print(f"{sensors} | {state} | L/R {left}/{right}", flush=True)
                last_snapshot = snapshot

                next_tick = max(next_tick + period, self.motion_now())
                time.sleep(max(0.0, min(next_tick, motion_deadline,
                                        heavy_correction_until,
                                        pwm_exit_advance_until if exit_advancing else math.inf) - self.motion_now()))
            else:
                # If the last read straddles the driving deadline, finish it at rest.
                self.service_sampling(finish=True)
                stop_reason = "Test time elapsed"

        except KeyboardInterrupt:
            stop_reason = "Stop signal received"
        except Exception as exc:
            stop_reason = f"Run fault: {exc}"
            status = 1
        finally:
            setup_stop_signals(signal.SIG_IGN)
            stop_requested_at = self.motion_now()
            try:
                if not stop_and_close(self.motor):
                    status = 1
            finally:
                try:
                    if self.dht is not None:
                        self.dht.stop()
                except Exception as exc:
                    print(f"DHT11 shutdown fault: {exc}", file=sys.stderr)
                    status = 1
                finally:
                    if self.gpio_channels:
                        try:
                            self.gpio.cleanup(self.gpio_channels)
                        except Exception as exc:
                            print(f"GPIO cleanup fault: {exc}", file=sys.stderr)
                            status = 1
        if motion_rows is not None:
            try:
                motion_rows.append(dict(
                    elapsed_time=None if started_at is None else stop_requested_at - started_at,
                    state=stop_reason, left_target=0, right_target=0, event="stop_requested",
                ))
                self.save_motion_log(motion_rows)
            except Exception as exc:
                print(f"Motion log write fault: {exc}", file=sys.stderr, flush=True)
                status = 1
            finally:
                if isinstance(motion_rows, RouteMotionLog):
                    motion_rows.stream.close()
        if self.duration is not None and last_snapshot is not None:
            print(f"Last motion decision: {last_snapshot}", flush=True)
        if motion_trace:
            print("Motion command changes (X1–X4, logical L/R):")
            for elapsed, bits, state, left, right in motion_trace:
                print(f"  +{elapsed:.3f}s {bits} | {state} | {left}/{right}")
            print(f"  +{stop_requested_at - started_at:.3f}s Stop requested")
        if recheck_sample is not None:
            bits = "".join(str(recheck_sample[name]) for name in DEFAULT_SENSOR_ORDER)
            print(f"Last zero-speed recheck sample (X1–X4): {bits}", flush=True)
        print(stop_reason, file=sys.stderr if status else sys.stdout, flush=True)
        return status


def main():
    parser = argparse.ArgumentParser(description="Four-channel RBE201TC line following")
    parser.add_argument("--duration", type=float, help="Timed motion trial without DHT11 collection")
    parser.add_argument("--acute-right-min-turn", type=float,
                        help="Isolated apex test: lock the next PWM pivot right; ignore line exits for this many seconds")
    parser.add_argument("--acute-right-max-turn", type=float, default=PWM_CORNER_PIVOT_SECONDS,
                        help="Total acute pivot limit including timed stage, up to 6 s (default: 3)")
    parser.add_argument("--pwm-corner-exit-advance", type=float, default=0.0,
                        help="Explicit short calibrated straight release after ordinary PWM pivot capture, up to 0.2 s; then resume feedback correction")
    parser.add_argument("--route-start", type=str.upper, choices=("P1", "P3", "P26"),
                        help="Experimental full-route gate: verify ordinary turns and four final-leg markers before acute mode")
    parser.add_argument("--acute-after-markers", type=int, metavar="N",
                        help="Confirm N transverse markers before enabling the acute pivot; count only without acute timing")
    parser.add_argument("--control-hz", type=float, default=CONTROL_HZ,
                        help="Target GPIO/control loop frequency, 50 to 200 Hz (default: 50)")
    parser.add_argument("--motion-log", action="store_true", help="Save control samples after a timed trial")
    parser.add_argument("--startup-pulse", action="store_true",
                        help="Enable a centered-only SPD 125, 0.4 s startup pulse for a timed PID trial")
    parser.add_argument("--line-loss-hold", type=float, default=LINE_LOSS_HOLD_SECONDS,
                        help=f"Hold the last command after line loss (default: {LINE_LOSS_HOLD_SECONDS:g} s)")
    parser.add_argument("--drive-mode", choices=tuple(DRIVE_OUTPUTS), default="pwm",
                        help="Motor command mode (default: pwm)")
    parser.add_argument("--pwm-base", nargs=4, type=int, metavar=("M1", "M2", "M3", "M4"),
                        help=f"Calibrated straight PWM for each wheel (1 to {MAX_BASE_PWM})")
    parser.add_argument("--pwm-corner-search-scale", type=float,
                        help="Fraction of the outer-wheel turning PWM used to search after line loss (default: 0.75)")
    parser.add_argument("--pwm-corner-pivot", nargs=4, type=int, metavar=("M1", "M2", "M3", "M4"),
                        help="Signed PWM for a right pivot after corner line loss; signs reverse for left")
    parser.add_argument("--pwm-left-corner-pivot", nargs=4, type=int, metavar=("M1", "M2", "M3", "M4"),
                        help="Optional independent left pivot PWM, with signs - - + +")
    parser.add_argument("--pwm-corner-advance", type=float, default=0.0,
                        help="Seconds of straight PWM after corner line loss, before the PWM pivot")
    parser.add_argument("--corner-boost", action="store_true",
                        help="Use strong correction for three adjacent black sensors")
    parser.add_argument("--corner-reverse", action="store_true",
                        help="Reverse the inner wheel slightly during strong SPD cornering")
    parser.add_argument("--corner-pivot", action="store_true",
                        help="Use opposite, equal SPD targets after a corner is recognized")
    parser.add_argument("--approach-spd", type=int,
                        help="Cap SPD while approaching a corner and after centering")
    parser.add_argument("--heavy-correction-spd", type=int,
                        help="Set the outer-wheel SPD cap for heavy correction or PID")
    parser.add_argument("--pid", action="store_true", help="Use PID for ordinary SPD line tracking")
    parser.add_argument("--kp", type=float, help="PID proportional gain (default: 1)")
    parser.add_argument("--ki", type=float, help="PID integral gain (default: 0)")
    parser.add_argument("--kd", type=float, help="PID derivative gain (default: 0)")
    parser.add_argument("--black-level", type=int, choices=(0, 1))
    parser.add_argument("--sensor-order", nargs=4, choices=DEFAULT_SENSOR_ORDER, metavar="X",
                        help="Sensor channels from physical left to right")
    parser.add_argument("--dry-run", nargs="+", metavar="BITS",
                        help="Evaluate 4-digit raw GPIO inputs in X1/X2/X3/X4 order with no hardware")
    args = parser.parse_args()
    if (not math.isfinite(args.pwm_corner_exit_advance) or not 0 <= args.pwm_corner_exit_advance <= 0.2):
        parser.error("--pwm-corner-exit-advance must be finite and between 0 and 0.2 seconds")
    if args.pwm_corner_exit_advance > 0 and (args.duration is None or args.drive_mode != "pwm"
                                          or args.pwm_base is None or not args.corner_boost
                                          or args.pwm_corner_pivot is None):
        parser.error("--pwm-corner-exit-advance requires a timed calibrated PWM corner-pivot trial")
    if args.acute_after_markers is not None:
        if (args.acute_after_markers < 1 or args.route_start is not None or args.dry_run is not None
                or args.duration is None or args.drive_mode != "pwm" or not args.corner_boost
                or args.pwm_corner_pivot is None):
            parser.error("--acute-after-markers requires a positive count and a timed PWM corner-pivot trial without --route-start")
    if args.route_start is not None and args.acute_right_min_turn is None:
        parser.error("--route-start requires --acute-right-min-turn and its timed PWM trial options")
    if args.acute_right_min_turn is not None:
        if (args.drive_mode != "pwm" or not args.corner_boost or args.pwm_corner_pivot is None
                or args.duration is None or args.dry_run is not None):
            parser.error("--acute-right-min-turn requires a timed PWM corner-pivot trial")
        if (not math.isfinite(args.acute_right_max_turn) or not 0 < args.acute_right_max_turn <= 6
                or not math.isfinite(args.acute_right_min_turn)
                or not 0 < args.acute_right_min_turn < args.acute_right_max_turn):
            parser.error("Acute times must satisfy 0 < min-turn < max-turn <= 6 seconds")
    elif args.acute_right_max_turn != PWM_CORNER_PIVOT_SECONDS:
        parser.error("--acute-right-max-turn requires --acute-right-min-turn")
    if not math.isfinite(args.control_hz) or not 50 <= args.control_hz <= 200:
        parser.error("--control-hz must be finite and between 50 and 200")
    if not math.isfinite(args.line_loss_hold) or args.line_loss_hold < 0:
        parser.error("--line-loss-hold must be finite and nonnegative")
    if args.motion_log and (args.duration is None or args.dry_run is not None):
        parser.error("--motion-log requires a timed trial on hardware (--duration)")
    if args.pwm_base is not None:
        if args.drive_mode != "pwm":
            parser.error("--pwm-base requires --drive-mode pwm")
        if not all(1 <= pwm <= MAX_BASE_PWM for pwm in args.pwm_base):
            parser.error(f"--pwm-base values must be between 1 and {MAX_BASE_PWM}")
    if args.pwm_corner_pivot is not None:
        if args.drive_mode != "pwm" or not args.corner_boost:
            parser.error("--pwm-corner-pivot requires PWM mode and --corner-boost")
        m1, m2, m3, m4 = args.pwm_corner_pivot
        if not (0 < m1 <= MAX_BASE_PWM and 0 < m2 <= MAX_BASE_PWM
                and -MAX_BASE_PWM <= m3 < 0 and -MAX_BASE_PWM <= m4 < 0):
            parser.error(f"--pwm-corner-pivot requires + + - - targets with magnitude 1 to {MAX_BASE_PWM}")
    if args.pwm_left_corner_pivot is not None:
        if args.pwm_corner_pivot is None:
            parser.error("--pwm-left-corner-pivot requires --pwm-corner-pivot")
        m1, m2, m3, m4 = args.pwm_left_corner_pivot
        if not (-MAX_BASE_PWM <= m1 < 0 and -MAX_BASE_PWM <= m2 < 0
                and 0 < m3 <= MAX_BASE_PWM and 0 < m4 <= MAX_BASE_PWM):
            parser.error(f"--pwm-left-corner-pivot requires - - + + targets with magnitude 1 to {MAX_BASE_PWM}")
    if not 0 <= args.pwm_corner_advance <= 1:
        parser.error("--pwm-corner-advance must be between 0 and 1 second")
    if args.pwm_corner_advance and args.pwm_corner_pivot is None:
        parser.error("--pwm-corner-advance requires --pwm-corner-pivot")
    search_scale = args.pwm_corner_search_scale
    if search_scale is not None:
        if args.drive_mode != "pwm" or not args.corner_boost:
            parser.error("--pwm-corner-search-scale requires PWM mode and --corner-boost")
        if not 0 < search_scale <= 1:
            parser.error("--pwm-corner-search-scale must be in (0, 1]")
    if args.startup_pulse and (
        args.duration is None or args.duration <= STARTUP_PULSE_SECONDS
        or args.drive_mode != "spd" or not args.pid or args.dry_run is not None
    ):
        parser.error("--startup-pulse requires a timed SPD PID trial longer than 0.4 s")
    if args.corner_reverse and (not args.corner_boost or args.drive_mode != "spd"):
        parser.error("--corner-reverse requires --corner-boost and --drive-mode spd")
    if args.corner_pivot and (not args.corner_boost or args.drive_mode != "spd"):
        parser.error("--corner-pivot requires --corner-boost and --drive-mode spd")
    if args.approach_spd is not None:
        if args.drive_mode != "spd":
            parser.error("--approach-spd requires --drive-mode spd")
        if not 1 <= args.approach_spd <= DRIVE_OUTPUTS["spd"][0]:
            parser.error(f"--approach-spd must be between 1 and {DRIVE_OUTPUTS['spd'][0]}")
    if args.heavy_correction_spd is not None:
        if args.approach_spd is None or args.corner_boost:
            parser.error("--heavy-correction-spd requires --approach-spd without --corner-boost")
        if not args.approach_spd <= args.heavy_correction_spd <= DRIVE_OUTPUTS["spd"][2]:
            parser.error(f"--heavy-correction-spd must be between --approach-spd and {DRIVE_OUTPUTS['spd'][2]}")
    pid_gains = None
    gains = (args.kp, args.ki, args.kd)
    if args.pid:
        if args.approach_spd is None or args.corner_boost:
            parser.error("--pid requires --approach-spd without --corner-boost")
        pid_gains = tuple(default if gain is None else gain for gain, default in zip(gains, (1.0, 0.0, 0.0)))
        if any(not math.isfinite(gain) or gain < 0 for gain in pid_gains):
            parser.error("PID gains must be finite and nonnegative")
    elif any(gain is not None for gain in gains):
        parser.error("--kp, --ki and --kd require --pid")
    if args.duration is not None:
        if not math.isfinite(args.duration) or args.duration <= 0:
            parser.error("--duration must be finite and positive")
        if args.black_level is None or args.sensor_order is None:
            parser.error("For a timed trial, enter the measured --black-level and --sensor-order")
    sensor_order = args.sensor_order or DEFAULT_SENSOR_ORDER
    if set(sensor_order) != set(DEFAULT_SENSOR_ORDER):
        parser.error("--sensor-order must include X1 through X4 exactly once")
    black_level = BLACK_LEVEL if args.black_level is None else args.black_level
    if args.dry_run is not None:
        pid = (LinePID(pid_gains, args.approach_spd, args.heavy_correction_spd or args.approach_spd)
               if pid_gains is not None else None)
        for tick, bits in enumerate(args.dry_run):
            if len(bits) != 4 or set(bits) - {"0", "1"}:
                parser.error("Dry-run input must have four GPIO digits, each 0 or 1")
            sensors = dict(zip(DEFAULT_SENSOR_ORDER, map(int, bits)))
            left, right, state = tracking_command(
                sensors, sensor_order, black_level, args.drive_mode, corner_boost=args.corner_boost,
                corner_inner=CORNER_REVERSE_SPD if args.corner_reverse else None,
                approach_spd=args.approach_spd,
            )
            if pid is not None and state in TRACKING_STATES:
                left, right = pid.update(sensors, sensor_order, black_level, tick / args.control_hz)
            elif state in ("Left corner", "Right corner"):
                if args.corner_pivot:
                    left, right = corner_pivot_speeds(1 if left > right else -1)
                    state = f"{state} / pivot"
            else:
                if pid is not None:
                    pid.reset()
                left, right = limit_tracking_speed(
                    left, right, state, args.approach_spd, args.heavy_correction_spd,
                )
            speeds = wheel_targets(left, right, args.pwm_base,
                                   right_pivot=args.pwm_corner_pivot, left_pivot=args.pwm_left_corner_pivot)
            print(f"{bits} | {state} | L/R {left}/{right} | {motion_frame(args.drive_mode, speeds)}")
        return 0
    return LineFollower(
        sensor_order, black_level, args.duration, args.drive_mode, corner_boost=args.corner_boost,
        corner_reverse=args.corner_reverse, approach_spd=args.approach_spd, corner_pivot=args.corner_pivot,
        heavy_correction_spd=args.heavy_correction_spd,
        pid_gains=pid_gains, motion_log=args.motion_log, line_loss_hold=args.line_loss_hold,
        startup_pulse=args.startup_pulse, pwm_base=args.pwm_base,
        pwm_corner_search_scale=search_scale if search_scale is not None else CORNER_SEARCH_SPEED_SCALE,
        pwm_corner_pivot=args.pwm_corner_pivot, pwm_corner_advance=args.pwm_corner_advance,
        pwm_left_corner_pivot=args.pwm_left_corner_pivot,
        control_hz=args.control_hz,
        acute_right_min_turn=args.acute_right_min_turn,
        acute_right_max_turn=args.acute_right_max_turn,
        route_start=args.route_start, pwm_corner_exit_advance=args.pwm_corner_exit_advance,
        acute_after_markers=args.acute_after_markers,
    ).run()


if __name__ == "__main__":
    sys.exit(main())
