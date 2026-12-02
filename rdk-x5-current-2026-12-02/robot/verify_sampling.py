"""Offline regression checks for the moving first read and paused retry."""
import csv
import io
import itertools
import tempfile
import unittest
from concurrent.futures import Future
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

import collect_while_driving as route
import line_follower as lf


class Clock:
    def __init__(self):
        self.now = 0.0

    def sleep(self, seconds):
        self.now += max(seconds, 0.000001)


class SamplingTests(unittest.TestCase):
    def test_unlimited_route_restarts_at_p30_and_finishes_after_p34(self):
        clock = Clock()
        car = lf.LineFollower(
            lf.DEFAULT_SENSOR_ORDER, 0, float("inf"), corner_boost=True, control_hz=200,
            motion_log=True, line_loss_hold=0, pwm_corner_advance=0.40,
            pwm_base=(500, 500, 525, 500), pwm_corner_pivot=(500, 500, -440, -400),
            pwm_left_corner_pivot=(-500, -500, 440, 400), acute_after_markers=30,
            acute_right_min_turn=1.2, acute_right_max_turn=4, pwm_corner_exit_advance=0.1,
        )
        car.acute_advance = 0.35
        car.setup = Mock()
        car.motor = Mock(mode="pwm")
        dht = lf.DHTPointCollector()
        sampler = car.sampling = route.RouteSampling(dht)
        requests = []

        def read(point, attempt):
            requests.append((point, attempt))
            status = "sensor_failure" if point in (30, 34) and attempt == 1 else "success"
            dht.records[str(point)] = {"Status": status}
            result = Future()
            result.set_result(status)
            return result

        bar = ["0000"] * 16 + ["1001"] * 140
        patterns = iter(["1001"] * 3 + bar * 29 + ["0000"] * 16 + ["1001"] * 83
                        + ["1000"] * 60 + ["1001"] * 410 + ["0000"] * 16
                        + ["0001"] * 76 + ["1111"] * 320 + ["1001"] * 120 + bar * 4
                        + ["1111"] * 2 + ["1001"] * 120 + ["1111"] * 240)
        def sensors():
            bits = next(patterns)
            if 0 < clock.now < 0.01:
                clock.sleep(421)
            return dict(zip(lf.DEFAULT_SENSOR_ORDER, map(int, bits)))
        car.read_sensors = sensors
        with tempfile.TemporaryDirectory() as folder, patch.object(lf, "MOTION_LOG_DIR", folder), patch.object(
            sampler.worker, "submit", side_effect=lambda fn, p, a: read(p, a)
        ), patch.object(lf.time, "monotonic", lambda: clock.now), patch.object(
            lf.time, "sleep", clock.sleep
        ), patch.object(lf, "setup_stop_signals"), redirect_stdout(io.StringIO()):
            self.assertEqual(car.run(), 0)
            with next(Path(folder).glob("motion_*.csv")).open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
        sampler.close()
        self.assertEqual(rows[-1]["state"], "Route complete: end of black line after P34")
        reacquired = next(i for i, row in enumerate(rows) if row["event"] == "line_reacquired"
                          and float(row["elapsed_time"]) > float(rows[-1]["elapsed_time"]) - 2)
        self.assertTrue(any(r["sent_frame"] == "$pwm:500,500,525,500#" for r in rows[reacquired:-1]))
        self.assertGreaterEqual(sum(r["event"] == "line_recheck" for r in rows[reacquired:-1]), 190)
        self.assertGreater(float(rows[-1]["elapsed_time"]), 420)
        self.assertIn(("P30 / forward restart", "$pwm:500,500,525,500#"),
                      [(r["state"], r["sent_frame"]) for r in rows])
        self.assertTrue(any(r["state"] == "Right correction" and
                            r["sent_frame"] == "$pwm:500,500,394,375#" for r in rows))
        self.assertTrue(any(r["event"] == "acute_right_completed" for r in rows))
        self.assertEqual(requests, [(p, a) for p in range(1, 35)
                                   for a in ((1, 2) if p in (30, 34) else (1,))])
        self.assertTrue(sampler.all_points_saved())

    def test_ordinary_and_acute_turn_timing_across_a_long_sampling_stop(self):
        for acute, expected in [(False, 0.40), (True, 0.35)]:
            clock = Clock()
            car = lf.LineFollower(lf.DEFAULT_SENSOR_ORDER, 0, 0.65, corner_boost=True,
                                  control_hz=200, motion_log=True, line_loss_hold=0,
                                  pwm_corner_advance=0.4, pwm_base=(500, 500, 525, 500),
                                  pwm_corner_pivot=(500, 500, -440, -400),
                                  acute_right_min_turn=1.2 if acute else None)
            car.acute_advance = 0.35
            car.acute_right_entry_seen = acute
            car.setup = Mock()
            car.motor = Mock(mode="pwm")
            patterns = itertools.chain(["1001", "0001"], itertools.repeat("1111"))
            car.read_sensors = lambda: dict(zip(lf.DEFAULT_SENSOR_ORDER, map(int, next(patterns))))
            car.save_motion_log = Mock()
            car.sampling = Mock()
            car.sampling.points.observe.return_value = None
            car.sampling.requires_stop.side_effect = lambda **kw: 0.15 <= clock.now < 1
            car.sampling.retry_until_valid.side_effect = lambda: clock.sleep(15)
            with patch.object(lf.time, "monotonic", lambda: clock.now), patch.object(
                lf.time, "sleep", clock.sleep
            ), patch.object(lf, "setup_stop_signals"), redirect_stdout(io.StringIO()):
                self.assertEqual(car.run(), 0)
            rows = car.save_motion_log.call_args.args[0]
            advance = next(r for r in rows if "PWM advance" in r["state"])
            pivot = next(r for r in rows if "PWM pivot" in r["state"])
            self.assertAlmostEqual(pivot["elapsed_time"] - advance["elapsed_time"], expected, delta=0.006)
            self.assertEqual(rows[-1]["state"], "Test time elapsed")
            self.assertAlmostEqual(car.paused_seconds, 15)
            self.assertAlmostEqual(rows[-1]["elapsed_time"], 0.65, delta=0.001)
            car.sampling.retry_until_valid.assert_called_once()
            self.assertTrue(any(r["command_sent"] for r in rows if 0.15 <= r["elapsed_time"] < 0.16))

    def test_more_than_three_retries_keep_one_csv_row_and_ignore_late_replies(self):
        clock = Clock()
        dht = lf.DHTPointCollector()
        dht.process = Mock()
        dht.process.poll.return_value = None
        wire = []

        def send(command):
            token = command.split()[1]
            wire.append((token, clock.now))
            if len(wire) == 2:
                dht._handle_result("DHT\t21\tOK\t99\t99")
                self.assertEqual(dht.records["21"]["Status"], "pending")
            if len(wire) == 3:
                return  # Request times out.
            if len(wire) < 5:
                dht._handle_result(f"DHT\t{token}\tERROR\tchecksum")
            else:
                dht._handle_result(f"DHT\t{token}\tOK\t45\t17.8")

        dht.process.stdin.write.side_effect = send
        sampler = route.RouteSampling(dht)
        sampler.point = 21
        dht.request_timeout = 0.35

        def immediate(function, *args):
            reply = Future()
            reply.set_result(function(*args))
            return reply

        with tempfile.TemporaryDirectory() as folder, patch.object(
            sampler.worker, "submit", side_effect=immediate
        ), patch.object(lf.time, "monotonic", lambda: clock.now), patch.object(
            lf.time, "sleep", clock.sleep
        ), redirect_stdout(io.StringIO()):
            dht.log_path = str(Path(folder) / "points.csv")
            sampler.submit()
            self.assertTrue(sampler.requires_stop())
            sampler.retry_until_valid()
            self.assertFalse(sampler.requires_stop())
            with open(dht.log_path, encoding="utf-8-sig") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 1)
            self.assertEqual((rows[0]["Detection point"], rows[0]["Status"], rows[0]["Attempts"]),
                             ("21", "success", "5"))
            self.assertEqual([t for t, _ in wire], ["21", "21.2", "21.3", "21.4", "21.5"])
            self.assertTrue(all(b[1] - a[1] >= 4.999 for a, b in zip(wire, wire[1:])))
        sampler.close()

    def test_good_first_read_keeps_driving(self):
        dht = Mock(request_timeout=0.35)
        sampler = route.RouteSampling(dht)
        first = Future()
        with patch.object(sampler.worker, "submit", return_value=first):
            sampler.begin(1)
            self.assertFalse(sampler.requires_stop())
            first.set_result("success")
            self.assertFalse(sampler.requires_stop())
            self.assertIsNone(sampler.pending)
        sampler.close()


if __name__ == "__main__":
    unittest.main()
