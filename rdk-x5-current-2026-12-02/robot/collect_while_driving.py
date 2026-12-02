"""Run the archived controller and observe its completed motion-log rows."""

import argparse
import math
import os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import sys
import time

from line_follower import (
    DEFAULT_SENSOR_ORDER, DHT_BINARY_NAME, DHTPointCollector, LineFollower, LogPersistenceError,
    MARKER_CONFIRM_SECONDS, MARKER_TURN_GUARD_SECONDS, MarkerCountGate,
)


class SamplingPoints:
    def __init__(self):
        self.count = 0
        self.apex_complete = False
        self.outgoing = MarkerCountGate(4)
        self.black_since = None
        self.left_bar_at = None
        self.center_seen = False

    def first_outgoing_bar(self, black, state, now):
        # The short P31 bar follows a wider shortcut crossing.
        if any(label in state for label in (" / PWM advance", " / PWM pivot", "PWM corner exit / advance")):
            self.black_since = self.left_bar_at = None
            return False
        if black:
            if self.black_since is None:
                self.black_since = now
            self.left_bar_at = None
            return False
        if self.black_since is not None:
            if MARKER_CONFIRM_SECONDS <= now - self.black_since <= 0.14:
                self.left_bar_at = now
                self.center_seen = False
            self.black_since = None
        if self.left_bar_at is None:
            return False
        elapsed = now - self.left_bar_at
        if elapsed <= MARKER_TURN_GUARD_SECONDS and state == "Centered":
            self.center_seen = True
        if elapsed >= MARKER_TURN_GUARD_SECONDS:
            self.left_bar_at = None
            return self.center_seen
        return False

    def observe(self, row):
        if self.count >= 34:
            return None
        if self.count < 30:
            confirmed = int(row.get("confirmed_markers") or 0)
            if confirmed == self.count + 1:
                self.count = confirmed
                return confirmed
            return None
        if row.get("event") == "acute_right_completed":
            self.apex_complete = True
            return None
        if not self.apex_complete or "X1" not in row:
            return None

        now = float(row["elapsed_time"])
        state = row["state"]
        black = all(int(row[key]) == 0 for key in DEFAULT_SENSOR_ORDER)
        if self.count == 30:
            confirmed = self.first_outgoing_bar(black, state, now)
        else:
            confirmed = self.outgoing.observe(black, state, now)
        if confirmed:
            self.count += 1
            return self.count
        return None


class RouteSampling:
    def __init__(self, dht):
        self.dht = dht
        self.points = SamplingPoints()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.point = None
        self.attempt = 0

    def read_once(self, point, attempt):
        dht = self.dht
        if dht.process is None or dht.output_closed or dht.process.poll() is not None:
            # Keep the run ID, CSV and point numbers when reopening the service.
            dht.stop()
            dht.stopping = dht.output_closed = False
            try:
                dht.start()
            except LogPersistenceError:
                raise
            except (RuntimeError, OSError) as exc:
                print(f"P{point:02}: cannot reopen DHT11 service: {exc}", flush=True)
                return "request_failure"
        dht.request(point, attempt)
        while True:
            dht.check_health()
            with dht.state_lock:
                status = dht.records[str(point)]["Status"]
            if status != "pending":
                return status
            time.sleep(0.005)

    def submit(self):
        self.attempt += 1
        self.sent_at = time.monotonic()
        self.pending = self.worker.submit(self.read_once, self.point, self.attempt)

    def begin(self, point):
        self.point = point
        self.attempt = 0
        self.submit()

    def requires_stop(self, finish=False):
        if self.pending is None:
            return False
        if not self.pending.done():
            return finish or time.monotonic() - self.sent_at >= self.dht.request_timeout
        if self.pending.result() != "success":
            return True
        self.pending = None
        return False

    def retry_until_valid(self):
        retry_at = time.monotonic() + 5.0
        while self.pending.result() != "success":
            print(f"P{self.point:02}: stopped; retry {self.attempt + 1} in about 5 s", flush=True)
            time.sleep(max(0.0, retry_at - time.monotonic()))
            self.submit()
            retry_at = self.sent_at + 5.0
        print(f"P{self.point:02}: valid reading saved after {self.attempt} attempt(s)", flush=True)
        self.pending = None

    def close(self):
        self.worker.shutdown(wait=True)
        if self.pending is not None:
            self.pending.result()

    def all_points_saved(self):
        with self.dht.state_lock:
            return all(self.dht.records.get(str(i), {}).get("Status") == "success"
                       for i in range(1, 35))


def main():
    parser = argparse.ArgumentParser(description="Stable marker30 route with background DHT11 sampling")
    parser.add_argument("seconds", nargs="?", type=float, help="legacy argument, ignored")
    args = parser.parse_args()
    if args.seconds is not None:
        print("Legacy duration argument ignored.", flush=True)
    print("Release: marker34-p30fix-2026-12-02", flush=True)
    print("Collect P01-P34, then follow the black line to its end. No overall time limit.", flush=True)
    follower = LineFollower(
        DEFAULT_SENSOR_ORDER, 0, math.inf, "pwm", control_hz=200,
        corner_boost=True, pwm_base=(500, 500, 525, 500),
        pwm_corner_pivot=(500, 500, -440, -400),
        pwm_left_corner_pivot=(-500, -500, 440, 400),
        pwm_corner_advance=0.40, line_loss_hold=0, pwm_corner_exit_advance=0.10,
        motion_log=True, acute_after_markers=30,
        acute_right_min_turn=1.2, acute_right_max_turn=4.8,
    )
    follower.acute_advance = 0.35
    dht = DHTPointCollector()
    if not os.access(dht.binary_path, os.X_OK):
        dht.binary_path = str(Path("/home/sunrise/RBE201TC") / DHT_BINARY_NAME)
    # Bound how far the vehicle can travel if the service does not answer.
    dht.request_timeout = 0.35
    follower.sampling = RouteSampling(dht)
    try:
        dht.start()
        result = follower.run()
    finally:
        try:
            follower.sampling.close()
        finally:
            dht.stop()
    valid = {int(key) for key, row in dht.records.items() if row["Status"] == "success"}
    missing = sorted(set(range(1, 35)) - valid)
    print(f"Temperature CSV: {dht.log_path}\nValid sampling points: {len(valid)}/34")
    print(f"Sampling pauses excluded from driving time: {follower.paused_seconds:.2f} s")
    if missing:
        print("Missing valid data: " + ", ".join(f"P{point:02}" for point in missing))
    return result or int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
