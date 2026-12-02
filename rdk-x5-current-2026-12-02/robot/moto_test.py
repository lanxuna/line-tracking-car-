#!/usr/bin/env python3

import argparse
import math
import signal
import sys
import time

from motor_board import (
    MotorBoard, interrupt_run, motion_frame, setup_stop_signals, stop_and_close,
)

MAX_TEST_PWM = 1200
MAX_PULSE_DURATION = 5


class YahboomMotorDriver(MotorBoard):
    """Keep the legacy SPD tests and add a PWM pulse matching line_follower.py."""

    def wait(self, seconds):
        deadline = time.monotonic() + seconds
        while True:
            self.poll_replies()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            time.sleep(min(0.02, remaining))

    def set_speed(self, m1, m2, m3, m4):
        limit = MAX_TEST_PWM if self.mode == "pwm" else 1000
        speeds = tuple(max(-limit, min(limit, value)) for value in (m1, m2, m3, m4))
        self.poll_replies()
        print(f"TX {motion_frame(self.mode, speeds)}", flush=True)
        self.drive(speeds)

    def stop_all_motors(self):
        self.stop()

    def read_encoders(self):
        self.write("$upload:1,0,0#")
        try:
            self.wait(0.2)
        finally:
            self.write("$upload:0,0,0#")

    def test_single_motor(self, channel, speed=300, duration=3):
        speeds = [0, 0, 0, 0]
        speeds[channel - 1] = speed
        self.set_speed(*speeds)
        self.wait(duration)
        self.stop()
        self.read_encoders()


def run_basic_test(driver):
    """Request a single short pulse, then return to the shutdown path."""
    driver.set_speed(150, 150, 150, 150)
    driver.wait(0.5)


def run_individual_test(driver):
    """Test each motor individually."""
    print("\n" + "="*50)
    print("Starting individual motor test")
    print("="*50)
    
    for ch in range(1, 5):
        driver.test_single_motor(ch, speed=400, duration=3)
        driver.wait(0.5)


def run_motor_pair_test(driver):
    """Run the motor pair test."""
    print("\n" + "="*50)
    print("Starting motor pair test")
    print("="*50)
    
    print("\n>>> Pivot left: left wheels reverse, right wheels forward")
    driver.set_speed(-400, -400, 400, 400)
    driver.wait(2)
    driver.stop_all_motors()
    driver.wait(0.5)
    
    print("\n>>> Moving forward: all motors rotate forward")
    driver.set_speed(300, 300, 300, 300)
    driver.wait(2)
    driver.stop_all_motors()
    driver.wait(0.5)
    
    driver.read_encoders()


def manual_control(driver):
    """Run manual control mode."""
    print("\n" + "="*50)
    print("Manual control mode (0.5 s per command)")
    print("="*50)
    print("Command format: speed1 speed2 speed3 speed4")
    print("Speed range: -1000 to 1000")
    print("Enter 'q' to quit | 's' to stop all motors")
    print("Example: 500 0 -300 200")
    print("="*50)
    
    while True:
        try:
            cmd = input("\nEnter four speed values: ").strip()
            
            if cmd.lower() == 'q':
                break
            elif cmd.lower() == 's':
                driver.stop_all_motors()
                continue
            
            parts = cmd.split()
            if len(parts) != 4:
                print("✗ Enter four speed values separated by spaces")
                continue
            
            speeds = [int(p) for p in parts]
            driver.set_speed(speeds[0], speeds[1], speeds[2], speeds[3])
            driver.wait(0.5)
            driver.stop()
            driver.read_encoders()
            
        except ValueError:
            print("✗ Enter valid integers")
        except KeyboardInterrupt:
            break


def main():
    parser = argparse.ArgumentParser(description="Yahboom motor checks")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check-serial", action="store_true",
                       help="Check motor type reply and send zero PWM only")
    modes.add_argument("--pulse", choices=("1", "2", "3", "4", "34", "all"),
                       help="Run a timed PWM pulse (34 drives M3 and M4 with the same electrical polarity)")
    modes.add_argument("--wheel-pwm", nargs=4, type=int, metavar=("M1", "M2", "M3", "M4"),
                       help="Run a timed pulse with independent signed logical PWM targets")
    parser.add_argument("--pwm", type=int,
                        help=f"PWM magnitude for --pulse (1–{MAX_TEST_PWM})")
    parser.add_argument("--duration", type=float, default=0.5,
                        help=f"PWM pulse duration in seconds (up to {MAX_PULSE_DURATION:g})")
    args = parser.parse_args()
    if args.wheel_pwm is not None and args.pwm is not None:
        parser.error("--wheel-pwm specifies all four PWM values")
    pwm = 180 if args.pwm is None else args.pwm
    speeds = args.wheel_pwm
    if args.pulse:
        if not 1 <= pwm <= MAX_TEST_PWM:
            parser.error(f"Pulse PWM must be in [1, {MAX_TEST_PWM}]")
        speeds = [pwm if args.pulse == "all" or str(channel) in args.pulse else 0
                  for channel in range(1, 5)]

    if speeds is not None:
        if not (math.isfinite(args.duration) and 0 < args.duration <= MAX_PULSE_DURATION):
            parser.error(f"Pulse duration must be in (0, {MAX_PULSE_DURATION:g}] seconds")
        magnitude = max(map(abs, speeds))
        if magnitude > MAX_TEST_PWM:
            parser.error(f"Wheel PWM must be in [-{MAX_TEST_PWM}, {MAX_TEST_PWM}]")

    if speeds is not None or args.check_serial:
        driver = YahboomMotorDriver("pwm", verbose=args.check_serial)
    else:
        driver = YahboomMotorDriver("spd", verbose=True)
        print("Legacy bench tests (wheels raised).")
        print("1. Four wheels, 0.5 s   2. Individual   3. Motor pairs   4. Manual")
        choice = input("Choose 1-4, or press Enter to exit: ").strip()
        test = {
            "1": run_basic_test, "2": run_individual_test,
            "3": run_motor_pair_test, "4": manual_control,
        }.get(choice)
        if test is None:
            return 0

    setup_stop_signals(interrupt_run)
    status = 0
    reason = None
    try:
        driver.connect()
        driver.stop()
        driver.configure()
        if speeds is not None:
            driver.set_speed(*speeds)
            driver.wait(args.duration)
        elif not args.check_serial:
            test(driver)
    except KeyboardInterrupt:
        reason = "Stop signal received."
    except Exception as exc:
        reason = f"Motor test fault: {exc}"
        status = 1
    finally:
        setup_stop_signals(signal.SIG_IGN)
        if not stop_and_close(driver):
            status = 1
    if reason:
        print(reason, file=sys.stderr if status else sys.stdout, flush=True)
    return status


if __name__ == "__main__":
    sys.exit(main())
