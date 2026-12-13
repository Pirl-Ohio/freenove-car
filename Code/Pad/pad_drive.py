#!/usr/bin/env python3
"""pad_drive: drive the car with a Bluetooth gamepad paired to the car's own Pi (pi-tv-hub).

Video-game layout for mecanum wheels:
  left stick   forward / back and strafe left / right            (twin-stick game layout)
  right stick  left / right turns the car (analog); up / down tilts the camera
  LT / RT      pan the head left / right, analog (it stays where you leave it); Y or R3 re-centres it
  LB / RB      gear down / up (40 / 70 / 100 % of the server's capped speed)
  A            horn (while held)
  Start        drive     Select  park (motors locked)
It starts parked every time a pad connects.

Two input sources: the car's own pad (/dev/input), and the hub's DualShock 4 (pi-tv-hub's robot-pad.service sends
its state over UDP :5010 in the same codes, 20 times a second, only from REMOTE_FROM). Buttons from either act at
once; the sticks and triggers come from whichever was used last. The hub's input counts as released if its packets
stop for REMOTE_TIMEOUT_S.

Talks to the Freenove server like any client (commands on :5000) and turns on its watchdog (CMD_WATCHDOG#300),
sending drive commands 20 times a second: if this program, the pads or the link die, the car stops by itself.
It holds the server's single command connection only while a pad is present, so the Freenove apps can use it
otherwise. Stdlib only; reads /dev/input directly (the user needs the input group).
When this file changes on disk it restarts itself into the new version (only while parked or with no pad), so a
new version can be copied in without restarting the service.
"""
from __future__ import annotations

import glob
import json
import math
import os
import select
import socket
import struct
import sys
import time

PAD_NAMES = ("Xbox Wireless Controller",)
PORT = 5000
REMOTE_PORT = 5010
REMOTE_FROM = set(os.environ.get("PAD_REMOTE_FROM", "192.168.50.224").split(","))   # the hub
REMOTE_TIMEOUT_S = 0.35
PRESENT_LINGER_S = 3.0      # keep the server connection this long after the last pad goes
WATCHDOG_MS = 300
RATE_HZ = 20
# Wheel power, as a share of full duty at the motor: gear maxima, and the least a moving wheel gets (these small
# geared motors stall below roughly a third, each at a slightly different point, so low power moved some wheels
# and not others).
GEARS = (0.4, 0.7, 1.0)
MIN_WHEEL = 0.22
SERVER_SCALE = 0.8          # the server multiplies CMD_MOTOR duties by this
# Mecanum wheels slip sideways, so strafing needs more power for the same effect: the more sideways the move, the
# more both the floor and the gear's maximum are raised, up to this factor (never past what the server allows).
STRAFE_BOOST = 1.5
DEADZONE = 0.12
# Within this many degrees of straight forward / back / left / right the left stick drives exactly that way, so a
# slight wobble at full throw doesn't strafe; directions in between are rescaled to stay continuous.
SNAP_DEG = 10.0
# Response curve for driving (stick and triggers): power = travel ** CURVE, so the first part of the travel is fine,
# slow control and full power arrives only at the very end. 1 = linear.
CURVE = 3.0
CAM_RATE = 110.0            # degrees per second at full stick
PAN_RANGE = (10, 170)
TILT_RANGE = (60, 160)      # 90 = level
CAM_CENTRE = (90, 90)
INVERT_TILT = False         # True = push up to look down (flight-style)
INVERT_PAN = True           # this car's pan servo turns the other way from the stick

# Linux input event codes (seen from the CX-9116 in X-input mode)
EV_KEY, EV_ABS = 1, 3
BTN_A, BTN_B, BTN_X, BTN_Y = 304, 305, 306, 307
BTN_LB, BTN_RB, BTN_SELECT, BTN_START, BTN_L3, BTN_R3 = 308, 309, 310, 311, 312, 313
ABS_LX, ABS_LY, ABS_LT, ABS_RX, ABS_RY, ABS_RT = 0, 1, 2, 3, 4, 5
STICK_MAX, TRIGGER_MAX = 65535, 1020

EVENT = struct.Struct("llHHi")
SELF = os.path.abspath(__file__)
SELF_MTIME = os.path.getmtime(SELF)


def updated() -> bool:
    """This file changed on disk (a new version was copied in): restart into it, when it's safe."""
    try:
        return os.path.getmtime(SELF) != SELF_MTIME
    except OSError:
        return False


def reload() -> None:
    log("new version on disk: restarting")
    os.execv(sys.executable, [sys.executable, SELF] + sys.argv[1:])


def log(*a) -> None:
    print(*a, flush=True)


def find_pad() -> str | None:
    for p in glob.glob("/sys/class/input/event*/device/name"):
        try:
            if open(p).read().strip() in PAD_NAMES:
                return "/dev/input/" + p.split("/")[4]
        except OSError:
            pass
    return None


def own_ip() -> str:
    """The address the server listens on (it binds to the Wi-Fi address, not localhost)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.50.1", 9))
        return s.getsockname()[0]
    finally:
        s.close()


def stick(v: int) -> float:
    x = (v - STICK_MAX / 2) / (STICK_MAX / 2)
    if abs(x) < DEADZONE:
        return 0.0
    return max(-1.0, min(1.0, (abs(x) - DEADZONE) / (1 - DEADZONE))) * (1 if x > 0 else -1)


def trigger(v: int) -> float:
    x = v / TRIGGER_MAX
    return 0.0 if x < 0.05 else min(1.0, x)


def server_cap() -> float:
    """FREENOVE_SPEED_LIMIT from the server's unit, if any: it scales what we send, so we make up for it."""
    try:
        env = os.popen("systemctl show freenove-car -p Environment --value 2>/dev/null").read()
        for kv in env.split():
            if kv.startswith("FREENOVE_SPEED_LIMIT="):
                return min(1.0, max(0.05, float(kv.split("=", 1)[1])))
    except (OSError, ValueError):
        pass
    return 1.0


def drive_stick(vx: int, vy: int) -> tuple[float, float]:
    """(forward, strafe) from the left stick: a round deadzone, and the curve applied to how far it's pushed, not to
    each axis, so the direction is exactly where it points (per-axis curves pull diagonals toward the axes)."""
    x = max(-1.0, min(1.0, (vx - STICK_MAX / 2) / (STICK_MAX / 2)))
    y = max(-1.0, min(1.0, -(vy - STICK_MAX / 2) / (STICK_MAX / 2)))
    # The pad reports its round stick stretched to a square (a corner reads full x AND full y, and along the top
    # edge a slight lean reads as a big x). Map the square back to the disc.
    x, y = x * (1 - y * y / 2) ** 0.5, y * (1 - x * x / 2) ** 0.5
    r = min(1.0, (x * x + y * y) ** 0.5)
    if r < DEADZONE:
        return 0.0, 0.0
    push = curve((r - DEADZONE) / (1 - DEADZONE))
    ang = snap(math.degrees(math.atan2(x, y)))          # 0 = forward, 90 = right
    return math.cos(math.radians(ang)) * push, math.sin(math.radians(ang)) * push


def snap(deg: float) -> float:
    """Snap to the nearest of forward / right / back / left within SNAP_DEG, rescaling the rest of each quadrant."""
    base = round(deg / 90.0) * 90.0
    off = deg - base
    if abs(off) <= SNAP_DEG:
        return base
    return base + (abs(off) - SNAP_DEG) / (45.0 - SNAP_DEG) * 45.0 * (1 if off > 0 else -1)


def curve(x: float) -> float:
    return (abs(x) ** CURVE) * (1 if x > 0 else -1) if x else 0.0


def mix(fwd: float, strafe: float, turn: float, top: float, factor: float = SERVER_SCALE) -> tuple[int, int, int, int]:
    """Mecanum mixing -> (front-left, back-left, front-right, back-right), the server's motor order, as CMD_MOTOR
    duties. Each moving wheel gets MIN_WHEEL up to the gear's share (`top`) of what the server lets through, at the
    motor; `factor` is what the server will multiply by (0.8 x any speed cap), so we divide it back out."""
    fl, bl = fwd + strafe + turn, fwd - strafe + turn
    fr, br = fwd - strafe - turn, fwd + strafe - turn
    m = max(1.0, abs(fl), abs(bl), abs(fr), abs(br))
    total = abs(fwd) + abs(strafe) + abs(turn)
    boost = 1.0 + (STRAFE_BOOST - 1.0) * (abs(strafe) / total if total else 0.0)
    out = []
    for w in (fl / m, bl / m, fr / m, br / m):
        if abs(w) < 0.02:
            out.append(0)
            continue
        most = max(MIN_WHEEL, top * factor)        # the gear's share of what the server lets through
        power = min(factor, (MIN_WHEEL + abs(w) * (most - MIN_WHEEL)) * boost)
        out.append(int(round(min(4095, power * 4095 / factor))) * (1 if w > 0 else -1))
    return tuple(out)


CENTRE_AXES = {ABS_LX: STICK_MAX // 2, ABS_LY: STICK_MAX // 2, ABS_RX: STICK_MAX // 2, ABS_RY: STICK_MAX // 2,
               ABS_LT: 0, ABS_RT: 0}


def active_input(axes: dict) -> bool:
    """Real use (not drift): a stick past a third, a trigger past a fifth."""
    return (max(abs(stick(axes[c])) for c in (ABS_LX, ABS_LY, ABS_RX, ABS_RY)) > 0.3 or
            max(trigger(axes[ABS_LT]), trigger(axes[ABS_RT])) > 0.2)


class Source:
    def __init__(self, name: str) -> None:
        self.name = name
        self.axes = dict(CENTRE_AXES)
        self.held: set[int] = set()
        self.last_active = 0.0

    def set_axis(self, code: int, val: int) -> None:
        if code in self.axes:
            self.axes[code] = val
            if active_input(self.axes):
                self.last_active = time.monotonic()


class LocalPad(Source):
    def __init__(self, path: str) -> None:
        super().__init__("car pad")
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)

    def read(self, on_key) -> bool:
        """Drain events; False if the pad went away."""
        try:
            data = os.read(self.fd, EVENT.size * 64)
        except BlockingIOError:
            return True
        except OSError:
            return False
        for i in range(0, len(data) - EVENT.size + 1, EVENT.size):
            _, _, typ, code, val = EVENT.unpack_from(data, i)
            if typ == EV_ABS:
                self.set_axis(code, val)
            elif typ == EV_KEY and val in (0, 1):
                (self.held.add if val else self.held.discard)(code)
                if val:
                    self.last_active = time.monotonic()
                on_key(self, code, val == 1)
        return True

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


class RemotePad(Source):
    """The hub's pad: JSON packets {"axes": {"0": v, ...}, "keys": [codes held]} on UDP REMOTE_PORT."""
    def __init__(self) -> None:
        super().__init__("hub pad")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", REMOTE_PORT))
        self.sock.setblocking(False)
        self.last_seen = 0.0

    def present(self) -> bool:
        return time.monotonic() - self.last_seen < REMOTE_TIMEOUT_S

    def read(self, on_key) -> None:
        while True:
            try:
                data, (ip, _) = self.sock.recvfrom(2048)
            except BlockingIOError:
                return
            if ip not in REMOTE_FROM:
                continue
            try:
                msg = json.loads(data)
                axes = {int(k): int(v) for k, v in msg.get("axes", {}).items()}
                keys = {int(k) for k in msg.get("keys", [])}
            except (ValueError, TypeError, AttributeError):
                continue
            self.last_seen = time.monotonic()
            for code, val in axes.items():
                self.set_axis(code, val)
            self.apply_keys(keys, on_key)

    def apply_keys(self, keys: set[int], on_key) -> None:
        for code in sorted(keys - self.held):
            self.held.add(code)
            self.last_active = time.monotonic()
            on_key(self, code, True)
        for code in sorted(self.held - keys):
            self.held.discard(code)
            on_key(self, code, False)

    def expire(self, on_key) -> None:
        """No packets lately: everything released, sticks centred."""
        if not self.present() and (self.held or self.axes != CENTRE_AXES):
            self.axes = dict(CENTRE_AXES)
            self.apply_keys(set(), on_key)


class Driver:
    def __init__(self, host: str) -> None:
        self.host = host
        self.sock: socket.socket | None = None
        self.local: LocalPad | None = None
        self.remote = RemotePad()
        self.parked, self.gear = True, 0
        self.pan, self.tilt = CAM_CENTRE
        self.sent_cam = (None, None)
        self.horn: set[str] = set()
        self.factor = SERVER_SCALE * server_cap()
        self.last_present = 0.0
        self.next_find = 0.0
        if self.factor < SERVER_SCALE:
            log("server speed cap in effect: x%.2f" % (self.factor / SERVER_SCALE))

    # --- the server
    def send(self, cmd: str) -> None:
        if self.sock:
            self.sock.sendall((cmd + "\n").encode())

    def connect(self) -> None:
        self.sock = socket.create_connection((self.host, PORT), timeout=3)
        self.sock.settimeout(None)
        self.send("CMD_WATCHDOG#%d" % WATCHDOG_MS)
        self.parked, self.horn = True, set()
        self.centre_camera()
        log("connected to the car; parked (Start / Options to drive)")

    def disconnect(self) -> None:
        if self.sock:
            try:
                self.send("CMD_MOTOR#0#0#0#0")
                self.send("CMD_BUZZER#0")
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            log("no pads: let go of the car")

    # --- camera
    def centre_camera(self) -> None:
        self.pan, self.tilt = CAM_CENTRE
        self.update_camera(force=True)

    def update_camera(self, force: bool = False) -> None:
        p, t = int(round(self.pan)), int(round(self.tilt))
        if force or p != self.sent_cam[0]:
            self.send("CMD_SERVO#0#%d" % p)
        if force or t != self.sent_cam[1]:
            self.send("CMD_SERVO#1#%d" % t)
        self.sent_cam = (p, t)

    # --- input
    def on_key(self, src: Source, code: int, down: bool) -> None:
        if code == BTN_A:
            was = bool(self.horn)
            (self.horn.add if down else self.horn.discard)(src.name)
            if bool(self.horn) != was:
                self.send("CMD_BUZZER#%d" % (1 if self.horn else 0))
        if not down:
            return
        if code == BTN_START and self.parked:
            self.parked = False
            log("driving (%s), gear %d" % (src.name, self.gear + 1))
        elif code == BTN_SELECT and not self.parked:
            self.parked = True
            log("parked")
        elif code == BTN_RB:
            self.gear = min(len(GEARS) - 1, self.gear + 1)
            log("gear", self.gear + 1)
        elif code == BTN_LB:
            self.gear = max(0, self.gear - 1)
            log("gear", self.gear + 1)
        elif code in (BTN_Y, BTN_R3):            # Y (Triangle on the hub's DS4) or R3: head straight ahead
            self.centre_camera()

    def driving_source(self) -> Source:
        srcs = [s for s in (self.local, self.remote) if s is not None]
        return max(srcs, key=lambda s: s.last_active)

    def tick(self, dt: float) -> None:
        a = self.driving_source().axes
        rx, ry = stick(a[ABS_RX]), stick(a[ABS_RY])
        look = trigger(a[ABS_RT]) - trigger(a[ABS_LT])     # triggers pan the head (right = R2)
        self.pan = max(PAN_RANGE[0], min(PAN_RANGE[1], self.pan + (look if INVERT_PAN else -look) * CAM_RATE * dt))
        self.tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], self.tilt + (ry if INVERT_TILT else -ry) * CAM_RATE * dt))
        self.update_camera()
        if self.parked:
            duties = (0, 0, 0, 0)
        else:
            fwd, strafe = drive_stick(a[ABS_LX], a[ABS_LY])
            turn = curve(rx)                                # right stick left / right turns the car
            duties = mix(fwd, strafe, turn, GEARS[self.gear], self.factor)
        self.send("CMD_MOTOR#%d#%d#%d#%d" % duties)

    # --- the loop
    def find_local(self) -> None:
        if self.local is None and time.monotonic() >= self.next_find:
            self.next_find = time.monotonic() + 1.0
            path = find_pad()
            if path:
                try:
                    self.local = LocalPad(path)
                    log("car pad connected")
                except OSError as e:          # udev may not have set the permissions yet
                    log("car pad not readable yet:", e)

    def run(self) -> None:
        last = time.monotonic()
        log("waiting for a pad (car pad: press Home; hub: Robot Car mode)")
        while True:
            self.find_local()
            fds = [self.remote.sock] + ([self.local.fd] if self.local else [])
            r, _, _ = select.select(fds, [], [], 1.0 / RATE_HZ)
            if self.local and self.local.fd in r and not self.local.read(self.on_key):
                log("car pad disconnected")
                for code in list(self.local.held):
                    self.on_key(self.local, code, False)
                self.local.close()
                self.local = None
            if self.remote.sock in r:
                was = self.remote.present()
                self.remote.read(self.on_key)
                if self.remote.present() and not was:
                    log("hub pad connected")
            self.remote.expire(self.on_key)
            now = time.monotonic()
            present = self.local is not None or self.remote.present()
            if present:
                self.last_present = now
            try:
                if present and self.sock is None:
                    self.connect()
                elif not present and self.sock and now - self.last_present > PRESENT_LINGER_S:
                    self.disconnect()
                if self.sock and now - last >= 1.0 / RATE_HZ:
                    self.tick(now - last)
                    last = now
            except OSError as e:
                log("car server:", e)
                self.sock = None
                time.sleep(1)
            if now - last >= 1.0 / RATE_HZ and self.sock is None:
                last = now
            if (self.parked or self.sock is None) and updated():
                self.disconnect()
                reload()


def main() -> None:
    host = sys.argv[1] if len(sys.argv) > 1 else own_ip()
    Driver(host).run()


if __name__ == "__main__":
    main()
