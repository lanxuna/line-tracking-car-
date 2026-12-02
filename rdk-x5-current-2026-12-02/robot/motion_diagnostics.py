#!/usr/bin/env python3
"""Request a single bounded SPD pulse for manual wheel observation."""

import argparse
import csv
import math
from pathlib import Path
import signal
import sys
import time
import uuid

from motor_board import (
    MotorBoard, interrupt_run, motion_frame, setup_stop_signals, stop_and_close,
)


MAX_SPD = 20
MAX_DURATION = 2.0
MAX_STRAIGHT_SPD = 150
HIGH_SPD_MAX_DURATION = 0.5
CORNER_STEP_MAX_DURATION = 0.5
FEEDBACK_LOG_DIR = Path(__file__).resolve().parent / "motion_logs"


class WheelFeedbackBoard(MotorBoard):
    def __init__(self):
        super().__init__("spd")
        self.upload_requested = False

    def enable_feedback(self):
        self.upload_requested = True
        self.write("$upload:1,0,1#")

    def close(self):
        # stop_and_close calls stop first, even if disabling reports fails.
        try:
            if self.upload_requested and self.ser is not None and self.ser.is_open:
                self.write("$upload:0,0,0#")
        finally:
            super().close()


def save_wheel_feedback(rows, started_at):
    FEEDBACK_LOG_DIR.mkdir(exist_ok=True)
    path = FEEDBACK_LOG_DIR / f"wheel_feedback_{uuid.uuid4().hex}.csv"
    with path.open("x", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("monotonic_time", "elapsed_time", "event", "stage",
                         "target_M1", "target_M2", "target_M3", "target_M4",
                         "raw_M1", "raw_M2", "raw_M3", "raw_M4", "serial_frame"))
        for timestamp, event, stage, targets, values, frame in rows:
            elapsed = "" if started_at is None else f"{timestamp - started_at:.6f}"
            writer.writerow((f"{timestamp:.6f}", elapsed, event, stage, *targets, *values, frame))
    print(f"Wheel feedback CSV: {path}", flush=True)


def print_corner_step_readings():
    import Hobot.GPIO as gpio

    from line_follower import TRACKING_PINS

    channels = []
    try:
        gpio.setmode(gpio.BOARD)
        for pin in TRACKING_PINS.values():
            gpio.setup(pin, gpio.IN)
            channels.append(pin)
        for index in range(3):
            if index:
                time.sleep(0.02)
            bits = "".join(str(gpio.input(pin)) for pin in channels)
            print(f"Post-stop sample {index + 1} (X1–X4): {bits}", flush=True)
    finally:
        if channels:
            gpio.cleanup(channels)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Single-pulse SPD motion diagnostics",
                                     allow_abbrev=False)
    parser.add_argument("--mode", required=True, choices=("straight", "pivot", "corner-step"))
    parser.add_argument("--direction", choices=("left", "right"))
    parser.add_argument("--spd", required=True, type=int,
                        help=f"SPD magnitude (straight/corner-step 1–{MAX_STRAIGHT_SPD}, pivot 1–{MAX_SPD})")
    parser.add_argument("--duration", required=True, type=float,
                        help=f"Pulse duration in seconds (0 < duration <= {MAX_DURATION:g})")
    parser.add_argument("--cruise-spd", type=int, help="Lower SPD after a straight startup pulse")
    parser.add_argument("--left-trim", type=int,
                        help="Subtract this many SPD units from the left side in a single straight pulse")
    parser.add_argument("--trim-delay", type=float,
                        help="Seconds of equal left/right targets before applying --left-trim")
    parser.add_argument("--cruise-duration", type=float, help="Time at the lower SPD in seconds")
    parser.add_argument("--recovery-test", choices=("left", "right"),
                        help="During cruise, command zero SPD on one side for 0.4 s, then restore it")
    parser.add_argument("--execute", action="store_true", help="Enable a real motor pulse")
    parser.add_argument("--wheel-feedback", action="store_true",
                        help="Save raw MSPD and MAll reports and command times to CSV after stopping")
    args = parser.parse_args(argv)
    if (args.mode != "straight") != (args.direction is not None):
        parser.error("--direction is required for pivot and corner-step")
    max_spd = MAX_SPD if args.mode == "pivot" else MAX_STRAIGHT_SPD
    if not 1 <= args.spd <= max_spd:
        parser.error(f"--spd must be an integer in [1, {max_spd}] for {args.mode}")
    if args.left_trim is not None:
        if args.mode != "straight" or args.cruise_spd is not None or args.cruise_duration is not None:
            parser.error("--left-trim requires a single straight pulse")
        if not 0 <= args.left_trim < args.spd:
            parser.error("--left-trim must be nonnegative and less than --spd")
    if not (math.isfinite(args.duration) and 0 < args.duration <= MAX_DURATION):
        parser.error(f"--duration must be finite and in (0, {MAX_DURATION:g}] seconds")
    if args.trim_delay is not None and (
        not args.left_trim or not math.isfinite(args.trim_delay)
        or not 0 <= args.trim_delay < args.duration
    ):
        parser.error("--trim-delay requires positive --left-trim and a finite delay in [0, duration)")
    if args.mode == "corner-step" and args.duration > CORNER_STEP_MAX_DURATION:
        parser.error(f"Corner steps require --duration <= {CORNER_STEP_MAX_DURATION:g} seconds")
    if args.spd > MAX_SPD and args.duration > HIGH_SPD_MAX_DURATION:
        parser.error(f"SPD above {MAX_SPD} requires --duration <= {HIGH_SPD_MAX_DURATION:g} seconds")
    if args.cruise_spd is not None or args.cruise_duration is not None:
        if args.mode != "straight" or args.cruise_spd is None or args.cruise_duration is None:
            parser.error("Cruise requires straight mode and both cruise options")
        if not 1 <= args.cruise_spd <= MAX_SPD or args.cruise_spd >= args.spd:
            parser.error(f"--cruise-spd must be in [1, {MAX_SPD}] and below --spd")
        if not (math.isfinite(args.cruise_duration)
                and 0 < args.cruise_duration <= MAX_DURATION - args.duration):
            parser.error(f"Cruise duration must be positive, with total motion at most {MAX_DURATION:g} seconds")
    if args.recovery_test and (args.cruise_duration is None or args.cruise_duration < 1.2):
        parser.error("--recovery-test requires both cruise options and --cruise-duration >= 1.2")

    left = -args.spd if args.direction == "left" else args.spd - (args.left_trim or 0)
    right = -args.spd if args.direction == "right" else args.spd
    speeds = (left, left, right, right)
    delay = args.trim_delay or 0.0
    initial_speeds = (args.spd,) * 4 if delay else speeds
    initial_duration = delay or args.duration
    frame = motion_frame("spd", initial_speeds)
    action = "Pulse plan" if args.execute else "Dry run"
    print(f"{action}: logical M1–M4 {initial_speeds}, frame {frame}, {initial_duration:g} s", flush=True)
    stages = [("Motion", initial_speeds, initial_duration)]
    if delay:
        stages.append(("Trim", speeds, args.duration - delay))
    if args.cruise_spd is not None:
        cruise_speeds = (args.cruise_spd,) * 4
        if args.recovery_test:
            left = 0 if args.recovery_test == "left" else args.cruise_spd
            right = 0 if args.recovery_test == "right" else args.cruise_spd
            stages.extend((
                ("Cruise", cruise_speeds, 0.4),
                ("Turn", (left, left, right, right), 0.4),
                ("Recovery", cruise_speeds, args.cruise_duration - 0.8),
            ))
        else:
            stages.append(("Cruise", cruise_speeds, args.cruise_duration))
    for label, targets, seconds in stages[1:]:
        print(f"{label} plan: {motion_frame('spd', targets)}, {seconds:g} s", flush=True)
    if not args.execute:
        return 0

    print("Keep the motor power switch immediately accessible. Watch all four wheels.",
          flush=True)
    board = WheelFeedbackBoard() if args.wheel_feedback else MotorBoard("spd")
    feedback_rows = [] if args.wheel_feedback else None
    no_values = ("",) * 4
    setup_stop_signals(interrupt_run)
    status = 0
    reason = None
    send_requested_at = None
    writes = []
    try:
        board.connect()
        board.stop()
        board.configure()
        board.poll_replies()
        if feedback_rows is not None:
            board.enable_feedback()
        send_requested_at = time.monotonic()
        deadline = send_requested_at
        for index, (label, targets, seconds) in enumerate(stages):
            deadline += seconds
            if index and time.monotonic() >= deadline:
                raise RuntimeError(f"{label} deadline passed before its write")
            board.drive(targets)
            writes.append((label, time.monotonic()))
            if feedback_rows is not None:
                feedback_rows.append((writes[-1][1], "command_written", label, targets,
                                      no_values, motion_frame("spd", targets)))
            while time.monotonic() < deadline:
                replies = board.poll_replies()
                if feedback_rows is not None and replies:
                    received_at = time.monotonic()
                    for reply in replies:
                        report_type = reply.lstrip("$").partition(":")[0].upper()
                        if report_type in ("MSPD", "MALL") and ":" in reply:
                            values = tuple(value.strip() for value in reply.split(":", 1)[1].split(","))
                            event = "wheel_feedback" if report_type == "MSPD" else "encoder_count"
                            if len(values) != 4:
                                event = "malformed_feedback"
                            feedback_rows.append((received_at, event, label, targets,
                                                  values if len(values) == 4 else no_values, reply))
                time.sleep(max(0.0, min(0.02, deadline - time.monotonic())))
    except KeyboardInterrupt:
        reason = "Stop signal received."
    except Exception as exc:
        reason = f"Motion diagnostic fault: {exc}"
        status = 1
    finally:
        setup_stop_signals(signal.SIG_IGN)
        stop_requested_at = time.monotonic()
        if not stop_and_close(board):
            status = 1
        print("Confirm all wheels physically stopped. Cut motor power immediately if they keep turning.",
              flush=True)
        if send_requested_at is not None:
            print(f"Motion write requested at monotonic {send_requested_at:.6f} s")
        for label, written_at in writes:
            print(f"{label} frame written at monotonic {written_at:.6f} s")
        print(f"Stop requested at monotonic {stop_requested_at:.6f} s", flush=True)
    if reason:
        print(reason, file=sys.stderr if status else sys.stdout, flush=True)
    if feedback_rows is not None:
        try:
            feedback_rows.append((stop_requested_at, "stop_requested", "", (0,) * 4, no_values, ""))
            save_wheel_feedback(feedback_rows, send_requested_at)
            count = sum(row[1] == "wheel_feedback" for row in feedback_rows)
            print(f"MSPD feedback rows: {count}", flush=True)
            count = sum(row[1] == "encoder_count" for row in feedback_rows)
            print(f"MAll encoder rows: {count}", flush=True)
        except OSError as exc:
            print(f"Wheel feedback CSV write fault: {exc}", file=sys.stderr, flush=True)
            status = 1
    if args.mode == "corner-step" and status == 0 and reason is None:
        try:
            print_corner_step_readings()
        except Exception as exc:
            print(f"Post-stop GPIO read fault: {exc}", file=sys.stderr, flush=True)
            status = 1
    return status


if __name__ == "__main__":
    sys.exit(main())
