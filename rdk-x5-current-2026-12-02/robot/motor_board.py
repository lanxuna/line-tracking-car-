"""Serial transport and logical M1–M4 direction mapping for both programs."""

import re
import signal
import sys
import time


SERIAL_PORT = "/dev/ttyUSB0"
SERIAL_BAUDRATE = 115200
MOTOR_TYPE = 3
MOTOR_DIRECTION = (1, 1, 1, 1)  # LF, LR, RF, RR; verify on the raised chassis.


def motion_frame(mode, speeds):
    if len(speeds) != len(MOTOR_DIRECTION):
        raise ValueError("A motor command requires four logical speeds")
    values = ",".join(str(speed * sign) for speed, sign in zip(speeds, MOTOR_DIRECTION))
    return f"${mode}:{values}#"


class MotorBoard:
    def __init__(self, mode="pwm", verbose=False):
        self.mode = mode
        self.verbose = verbose
        self.ser = None
        self.rx_tail = b""

    def connect(self):
        import serial

        self.ser = serial.Serial(
            SERIAL_PORT, SERIAL_BAUDRATE, timeout=0, write_timeout=0.1, exclusive=True,
        )
        time.sleep(0.15)
        self.poll_replies()

    def write(self, command):
        payload = command.encode("ascii")
        if self.ser.write(payload) != len(payload):
            raise OSError(f"Short serial write for {command}")

    def poll_replies(self):
        """Read complete replies without waiting for a newline or blocking control."""
        data = self.rx_tail + self.ser.read(min(self.ser.in_waiting, 4096))
        *frames, self.rx_tail = re.split(rb"[\r\n#]", data)
        replies = [frame.decode("ascii", errors="replace").strip() for frame in frames if frame.strip()]
        # Some firmware emits a bare failure without a line terminator.
        partial = self.rx_tail.lstrip().lower()
        for reply in replies:
            if self.verbose:
                print(f"RX {reply}", flush=True)
            if re.match(r"\$?fail\b", reply.lower()):
                raise RuntimeError(f"Driver rejected a command: {reply}")
        if partial.lstrip(b"$").startswith(b"fail,"):
            raise RuntimeError(f"Driver rejected a command: {self.rx_tail!r}")
        if len(self.rx_tail) > 4096:
            raise RuntimeError("Serial reply exceeded the frame limit without a terminator")
        return replies

    def configure(self):
        command = f"$mtype:{MOTOR_TYPE}#"
        self.poll_replies()
        print(f"TX {command}", flush=True)
        self.write(command)
        deadline = time.monotonic() + 0.8
        ack = rf"(?:\$?mtype(?::{MOTOR_TYPE})?[\s,=:+]*)?ok(?:[\s,].*)?"
        while time.monotonic() < deadline:
            replies = self.poll_replies()
            for reply in replies:
                # This board reports "Set mtype:OK!" after setting the type.
                normalized = reply.lower()
                if normalized == "set mtype:ok!" or re.fullmatch(ack, normalized):
                    print(f"Motor type {MOTOR_TYPE} acknowledged: {reply}", flush=True)
                    return
            time.sleep(0.01)
        raise RuntimeError(f"No positive reply to {command}; partial RX: {self.rx_tail!r}")

    def drive(self, speeds):
        self.write(motion_frame(self.mode, speeds))

    def stop(self):
        """Request zero output, leaving direct PWM at zero after an SPD run."""
        if self.ser is None:
            return
        if not self.ser.is_open:
            raise OSError("Serial port is closed; cut motor power")
        zero = (0, 0, 0, 0)
        pwm_zero = motion_frame("pwm", zero)
        commands = (pwm_zero, pwm_zero)
        if self.mode == "spd":
            commands = (motion_frame("spd", zero), *commands)
        errors = []
        for command in commands:
            try:
                self.write(command)
            except Exception as exc:
                errors.append(str(exc))
            time.sleep(0.05)
        # Observe late replies before closing. Old motion errors may arrive here too.
        deadline = time.monotonic() + 0.1
        while time.monotonic() < deadline:
            try:
                self.poll_replies()
            except Exception as exc:
                errors.append(str(exc))
                break
            time.sleep(0.01)
        if errors:
            raise RuntimeError("Stop transmission/reply fault; cut motor power. " + " | ".join(errors))
        print(f"Stop frames written: {', '.join(commands)}. Wheel stop unverified.", flush=True)

    def close(self):
        if self.ser is not None:
            self.ser.close()


def stop_and_close(board):
    ok = True
    try:
        board.stop()
    except Exception as exc:
        print(f"Motor stop fault: {exc}", file=sys.stderr, flush=True)
        ok = False
    finally:
        try:
            board.close()
        except Exception as exc:
            print(f"Serial close fault: {exc}", file=sys.stderr, flush=True)
            ok = False
    return ok


def interrupt_run(signum, frame):
    raise KeyboardInterrupt


def setup_stop_signals(handler):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGTSTP):
        signal.signal(sig, handler)
