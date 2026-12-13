#!/usr/bin/env python3
"""pad_drive: drive the car with a Bluetooth gamepad paired to the car's own Pi (pi-tv-hub).

Video-game layout for mecanum wheels:
  left stick   forward / back and strafe left / right            (twin-stick game layout)
  right stick  left / right turns the car (analog); up / down tilts the camera
  LT / RT      pan the head left / right, analog (it stays where you leave it); Y or R3 re-centres it
  B            the hub's on-screen HUD on / off
  D-pad up     the controls card; again: the full menu (head centre calibration, locks, HUD, guide lines)
  LB / RB      gear down / up (40 / 70 / 100 % of the server's capped speed), on release, if no combo was used
  LB + X       record on / off on the hub (DS4: L1 + Square)
  RB + D-pad left  the hub saves the last 2 minutes of video (DS4: R1 + D-pad left)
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
ABS_HAT_X, ABS_HAT_Y = 16, 17
# The D-pad, passed on as virtual buttons (pressed / released as the hat moves).
HAT_UP, HAT_DOWN, HAT_LEFT, HAT_RIGHT = 900, 901, 902, 903
STATUS_PORT = int(os.environ.get("PAD_STATUS_PORT", "5011"))   # state for the hub's Robot Car overlay
CALIB_FILE = os.path.expanduser("~/.config/freenove/head.json")
# HUD setup (the hub's Robot Car overlay): D-pad left enters / leaves it (parked only), D-pad up / down chooses, LB / RB
# adjust (held: repeats). Saved on the car; the hub draws the guides from these.
HUD_FILE = os.path.expanduser("~/.config/freenove/hud.json")
# Low power after LOW minutes without pad input, switch off after OFF minutes (0 = never). Set in the full menu; the
# server reads the same file for its own fallback (switch off when nothing at all is connected).
POWER_FILE = os.path.expanduser("~/.config/freenove/power.json")
LOW_CHOICES = [2, 5, 10, 15, 30, 0]
OFF_CHOICES = [15, 30, 60, 120, 0]
# "Your lines": guide lines placed by hand on the screen over tape on the floor (positions 0..1 across / down the
# picture, with the head centred). The left stick moves the selected handle.
HUD_HANDLES = [("lf", "left line, far end"), ("ln", "left line, near end"), ("rf", "right line, far end"),
               ("rn", "right line, near end"), ("clear", "clearance line")]
HUD_LINES_DEFAULT = {"ln": [0.30, 0.95], "lf": [0.42, 0.62], "rn": [0.70, 0.95], "rf": [0.58, 0.62], "clear": 0.45}
HANDLE_SPEED = 0.25         # screen widths per second at full stick
HUD_ITEMS = [  # key, step, label (defaults come from the hub's config/robot.toml)
    ("camera_height_cm", 0.5, "lens height"), ("width_cm", 0.5, "car width"),
    ("camera_to_front_cm", 0.5, "lens to front"), ("top_cm", 0.5, "car top"),
    ("lens_offset_cm", 0.5, "lens to pan axis"), ("tilt_trim_deg", 0.25, "tilt trim"),
    ("pan_trim_deg", 0.25, "pan trim"), ("fov_scale", 0.01, "field of view"),
]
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
        self.hat = [0, 0]

    def hat_axis(self, code: int, val: int, on_key) -> None:
        """The D-pad as buttons: release the old direction, press the new one."""
        i = 0 if code == ABS_HAT_X else 1
        val = (val > 0) - (val < 0)
        if val == self.hat[i]:
            return
        keys = (HAT_LEFT, HAT_RIGHT) if i == 0 else (HAT_UP, HAT_DOWN)
        if self.hat[i]:
            on_key(self, keys[self.hat[i] > 0], False)
        self.hat[i] = val
        if val:
            self.last_active = time.monotonic()
            on_key(self, keys[val > 0], True)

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
            if typ == EV_ABS and code in (ABS_HAT_X, ABS_HAT_Y):
                self.hat_axis(code, val, on_key)
            elif typ == EV_ABS:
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
                if code in (ABS_HAT_X, ABS_HAT_Y):
                    self.hat_axis(code, val, on_key)
                else:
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
        if not self.present() and (self.held or self.axes != CENTRE_AXES or any(self.hat)):
            self.axes = dict(CENTRE_AXES)
            self.hat_axis(ABS_HAT_X, 0, on_key)
            self.hat_axis(ABS_HAT_Y, 0, on_key)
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
        # Head: locks, the help overlay, and a "practical centre" set by holding Y / Triangle (saved on the car).
        self.lock_pan = self.lock_tilt = False
        self.help = False
        self.menu: str | None = None            # None / "quick" (the card) / "full" (the full-screen menu)
        self.menu_sel, self.menu_page, self.combo_wait = 0, None, False
        self.calib_mode, self.calib_prev = False, None
        self.power = {"low_min": 5, "off_min": 60}
        self.power.update(load_json(POWER_FILE))
        self.low_power, self.off_sent = False, False
        self.turning = False
        # Button combos for the hub's video (LB + X: record, RB + D-pad left: save the last 2 minutes), passed in the
        # status as counters that go up once per combo; `boot` tells the hub when they start over.
        self.rec_seq = self.replay_seq = 0
        self.boot = int(time.time())
        self.bumpers: dict = {}                 # (source, LB / RB) -> a combo was used while it was held
        self.last_input = time.monotonic()
        self.hud_visible = load_json(HUD_FILE).get("visible", True)
        self.calib = load_calib()
        self.hud = load_json(HUD_FILE)
        self.hud_setup, self.hud_sel = False, 0
        self.pre_setup_locks = (False, False)
        self.hud_rep = None                     # (key code, next repeat time) while LB / RB is held in setup
        self.beep_off_at = 0.0
        # Sensors (polled from the server) and the status sent to the hub.
        self.battery: float | None = None
        self.dist: float | None = None
        self.rx = b""
        self.next_power = self.next_sonic = self.next_status = 0.0
        self.status_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.hub = os.environ.get("PAD_STATUS_TO") or next(
            (ip for ip in sorted(REMOTE_FROM) if not ip.startswith("127.")), None)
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
        self.last_input, self.low_power, self.off_sent = time.monotonic(), False, False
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
    def centre(self) -> tuple[float, float]:
        """The head's centre: the practical one set with a long Y / Triangle press, if calibration is on."""
        if self.calib.get("on") and "pan" in self.calib:
            return float(self.calib["pan"]), float(self.calib["tilt"])
        return CAM_CENTRE

    def centre_camera(self) -> None:
        self.pan, self.tilt = self.centre()
        self.update_camera(force=True)

    def set_centre(self) -> None:
        self.calib = {"pan": int(round(self.pan)), "tilt": int(round(self.tilt)), "on": True}
        save_calib(self.calib)
        log("head centre set to pan %d, tilt %d" % (self.calib["pan"], self.calib["tilt"]))
        self.send("CMD_BUZZER#1")                    # a short beep to confirm
        self.beep_off_at = time.monotonic() + 0.15

    def update_camera(self, force: bool = False) -> None:
        p, t = int(round(self.pan)), int(round(self.tilt))
        if force or p != self.sent_cam[0]:
            self.send("CMD_SERVO#0#%d" % p)
        if force or t != self.sent_cam[1]:
            self.send("CMD_SERVO#1#%d" % t)
        self.sent_cam = (p, t)

    # --- input
    def combo(self, src: Source, bumper: int, kind: str) -> None:
        """A video combo (driving layer / quick card): count it, tell the hub at once, and keep the bumper's release
        from changing gear."""
        if kind == "rec":
            self.rec_seq += 1
        else:
            self.replay_seq += 1
        self.bumpers[(src.name, bumper)] = True
        self.next_status = 0.0
        log("combo:", "record on / off" if kind == "rec" else "save the last 2 minutes")

    def bumper_released(self, src: Source, code: int) -> None:
        """LB / RB change gear when let go, if the press began in the driving layer and no combo was used."""
        used = self.bumpers.pop((src.name, code), None)
        if used is not False or self.calib_mode or self.hud_setup or self.menu == "full" or self.low_power:
            return
        if code == BTN_RB:
            self.gear = min(len(GEARS) - 1, self.gear + 1)
        else:
            self.gear = max(0, self.gear - 1)
        log("gear", self.gear + 1)

    def on_key(self, src: Source, code: int, down: bool) -> None:
        """Buttons, in layers: head-centre calibration > HUD setup > the full menu > the quick card > driving."""
        if code == BTN_A and not self.calib_mode and self.menu != "full":
            was = bool(self.horn)
            (self.horn.add if down else self.horn.discard)(src.name)
            if bool(self.horn) != was:
                self.send("CMD_BUZZER#%d" % (1 if self.horn else 0))
        if code in (BTN_LB, BTN_RB) and not down and self.hud_rep and self.hud_rep[0] == code:
            self.hud_rep = None
        if down:
            self.last_input = time.monotonic()
            if self.low_power:                   # any button wakes the car (and does nothing else)
                self.wake()
                return
        if not down:
            if code in (BTN_LB, BTN_RB):
                self.bumper_released(src, code)
            return
        if self.calib_mode:
            self.calib_key(code)
            return
        if self.hud_setup:
            self.setup_key(code)
            return
        if self.menu == "full":
            self.menu_key(src, code)
            return
        if self.menu == "quick":
            if code == HAT_UP:                   # the quick card -> the full menu (parks the car)
                self.menu, self.menu_sel, self.combo_wait = "full", 0, False
                self.parked = True
                return
            if code == BTN_B:                    # Circle closes the card
                self.menu = None
                return
        elif code == HAT_UP:                     # D-pad up: the quick card
            self.menu = "quick"
            return
        if code == BTN_B:                        # B (Circle on the DS4): the whole HUD on / off
            self.set_hud_visible(not self.hud_visible)
            return
        if code == BTN_START and self.parked:
            self.parked = False
            log("driving (%s), gear %d" % (src.name, self.gear + 1))
        elif code == BTN_SELECT and not self.parked:
            self.parked = True
            log("parked")
        elif code == BTN_LB:                     # gear down when let go (L1 + Square is a combo instead)
            self.bumpers[(src.name, code)] = False
            if BTN_X in src.held:
                self.combo(src, BTN_LB, "rec")
        elif code == BTN_RB:                     # gear up when let go (R1 + D-pad left is a combo instead)
            self.bumpers[(src.name, code)] = False
            if src.hat[0] < 0:
                self.combo(src, BTN_RB, "replay")
        elif code == BTN_X and (src.name, BTN_LB) in self.bumpers and BTN_LB in src.held:
            self.combo(src, BTN_LB, "rec")       # LB + X (L1 + Square): record on / off on the hub
        elif code == HAT_LEFT and (src.name, BTN_RB) in self.bumpers and BTN_RB in src.held:
            self.combo(src, BTN_RB, "replay")    # RB + D-pad left (R1 + D-pad left): save the last 2 minutes
        elif code in (BTN_Y, BTN_R3):            # Y (Triangle) or R3: head to its centre
            self.centre_camera()
        elif code == BTN_L3:                     # L3: lock / unlock the whole head
            locked = self.lock_pan and self.lock_tilt
            self.lock_pan = self.lock_tilt = not locked
            log("head", "unlocked" if locked else "locked")
        elif code == HAT_RIGHT:                  # D-pad right: image stabilisation on / off (the hub does it)
            self.hud["stab"] = not self.hud.get("stab")
            save_json(HUD_FILE, self.hud)
            log("image stabilisation", "on" if self.hud["stab"] else "off")
        elif code == HAT_DOWN:                   # D-pad down: lock / unlock left-right only
            self.lock_pan = not self.lock_pan
            self.lock_tilt = False if not self.lock_pan else self.lock_tilt
            log("head pan", "locked" if self.lock_pan else "unlocked")

    # --- low power and switching off
    def wake(self) -> None:
        self.low_power = False
        self.send("CMD_LOWPOWER#0")
        self.update_camera(force=True)           # the servos hold the head again
        log("awake")

    def check_power(self, now: float, axes: dict) -> None:
        if active_input(axes):
            self.last_input = now
            if self.low_power:
                self.wake()
        idle = now - self.last_input
        low, off = float(self.power.get("low_min", 5)), float(self.power.get("off_min", 60))
        if not self.low_power and low > 0 and idle >= low * 60 and not (self.calib_mode or self.hud_setup):
            self.low_power, self.parked, self.menu = True, True, None
            self.send("CMD_LOWPOWER#1")
            log("low power (no input for %g min)" % low)
        if off > 0 and idle >= off * 60 and not self.off_sent:
            self.off_sent = True
            log("switching the car off (no input for %g min)" % off)
            self.send("CMD_SHUTDOWN")

    def off_in(self, now: float) -> float | None:
        off = float(self.power.get("off_min", 60))
        return None if off <= 0 else max(0.0, off * 60 - (now - self.last_input))

    def set_hud_visible(self, on: bool) -> None:
        self.hud_visible = on
        self.hud["visible"] = on
        save_json(HUD_FILE, self.hud)

    # --- the full menu (D-pad up twice): the car is parked while it's open
    def lock_name(self) -> str:
        return "full" if self.lock_pan and self.lock_tilt else "left-right" if self.lock_pan else \
            "tilt" if self.lock_tilt else "off"

    def menu_items(self) -> list[dict]:
        has = "pan" in self.calib
        return [
            {"key": "centre", "label": "Head to centre", "value": "",
             "desc": "Points the head at its centre. While driving, Triangle (car pad: Y) does the same."},
            {"key": "calib", "label": "Head centre calibration", "value": "press L1 + R1",
             "desc": "Sets where \"straight ahead and level\" is, if the head is mounted a little crooked. "
                     "Select this, then press L1 and R1 together to start. You then aim the head with L2 / R2 and "
                     "the right stick, and save with Cross. Square goes back to the servo's own centre, Circle "
                     "cancels."},
            {"key": "calib_on", "label": "Use the calibrated centre", "value": ("on" if self.calib.get("on") else "off")
             if has else "not set yet",
             "desc": "On: Triangle and the guide lines use the centre you set in calibration. Off: the servo's own "
                     "centre. D-pad left / right changes it." + ("" if has else " Set a centre first.")},
            {"key": "lock", "label": "Head lock", "value": self.lock_name(),
             "desc": "Off: the head moves with L2 / R2 and the right stick. Left-right: only tilting works. Full: "
                     "the head stays put. D-pad left / right changes it. Shortcuts while driving: L3 locks the "
                     "whole head, D-pad down locks left-right."},
            {"key": "hud", "label": "HUD", "value": "shown" if self.hud_visible else "hidden",
             "desc": "The overlay on the TV: battery, status, guide lines. Circle shows / hides it while driving; "
                     "the line at the bottom of the screen always says how to get it back."},
            {"key": "hudsetup", "label": "Line up the guide lines", "value": "",
             "desc": "Opens guide-line setup: tape on the floor, then move the yellow lines onto it with the left "
                     "stick. Cross to start; D-pad left finishes it."},
            {"key": "guide", "label": "Guide style", "value": "your lines" if self.hud_page() == "lines" else "measured",
             "desc": "Your lines: placed by hand over tape (recommended). Measured: worked out from the car's "
                     "measurements and the head's angle. D-pad left / right changes it."},
            {"key": "stab", "label": "Image stabilisation", "value": "on" if self.hud.get("stab") else "off",
             "desc": "On: the hub takes the head's shake out of the picture (it zooms in a little, about 7 %, so the "
                     "edges don't show, and follows the head when you move it on purpose). Costs the hub a few "
                     "milliseconds per frame. Off: the picture exactly as the camera sees it. "
                     "D-pad left / right changes it here; while driving, D-pad right switches it."},
            {"key": "low_min", "label": "Low power after", "value": self.minutes(self.power.get("low_min", 5)),
             "desc": "With no button or stick used for this long, the car saves its battery: parked, head released, "
                     "video at 360p and 2 frames a second. Any button or stick wakes it. D-pad left / right changes it."},
            {"key": "off_min", "label": "Switch off after", "value": self.minutes(self.power.get("off_min", 60)),
             "desc": "With no button or stick used for this long, the car switches itself off (the screen warns "
                     "first). To turn it on again, switch the car off and on with its power switch. It also switches "
                     "off after this long when no pad and no screen is connected at all. D-pad left / right changes it."},
            {"key": "controls", "label": "All controls", "value": "",
             "desc": "A full-screen list of every button, for both pads."},
        ]

    @staticmethod
    def minutes(v) -> str:
        return "never" if not v else "%g min" % float(v)

    def menu_key(self, src: Source, code: int) -> None:
        items = self.menu_items()
        if self.menu_page == "controls":         # the full-screen controls page: any of these goes back
            if code in (BTN_B, BTN_A, HAT_LEFT):
                self.menu_page = None
            return
        if code == BTN_B:                        # Circle: close the menu
            self.menu, self.combo_wait = None, False
            return
        if code in (HAT_UP, HAT_DOWN):
            self.menu_sel = (self.menu_sel + (1 if code == HAT_DOWN else -1)) % len(items)
            self.combo_wait = False
            return
        key = items[self.menu_sel]["key"]
        if code in (HAT_LEFT, HAT_RIGHT):
            step = 1 if code == HAT_RIGHT else -1
            if key == "calib_on" and "pan" in self.calib:
                self.calib["on"] = not self.calib.get("on")
                save_calib(self.calib)
            elif key == "lock":
                order = ["off", "left-right", "full"]
                nxt = order[(order.index(self.lock_name()) + step) % 3 if self.lock_name() in order else 0]
                self.lock_pan, self.lock_tilt = nxt != "off", nxt == "full"
            elif key == "hud":
                self.set_hud_visible(not self.hud_visible)
            elif key == "guide":
                self.hud["guide"] = "measured" if self.hud_page() == "lines" else "lines"
                save_json(HUD_FILE, self.hud)
            elif key == "stab":
                self.hud["stab"] = not self.hud.get("stab")
                save_json(HUD_FILE, self.hud)
            elif key in ("low_min", "off_min"):
                choices = LOW_CHOICES if key == "low_min" else OFF_CHOICES
                cur = self.power.get(key, choices[1])
                i = choices.index(cur) if cur in choices else 1
                self.power[key] = choices[(i + step) % len(choices)]
                save_json(POWER_FILE, self.power)
            return
        if key == "calib" and code in (BTN_LB, BTN_RB):
            other = BTN_RB if code == BTN_LB else BTN_LB
            if any(other in s.held for s in (self.local, self.remote) if s):
                self.start_calib()               # L1 + R1 together
            return
        if code != BTN_A:                        # Cross selects
            return
        if key == "centre":
            self.centre_camera()
        elif key == "calib":
            self.combo_wait = True               # the panel asks for L1 + R1
        elif key in ("calib_on", "hud", "guide", "stab", "low_min", "off_min"):
            self.menu_key(src, HAT_RIGHT)
        elif key == "lock":
            self.menu_key(src, HAT_RIGHT)
        elif key == "hudsetup":
            self.menu = None
            self.start_setup()
        elif key == "controls":
            self.menu_page = "controls"

    def start_setup(self) -> None:
        self.hud_setup = True
        self.parked = True
        self.pre_setup_locks = (self.lock_pan, self.lock_tilt)
        self.centre_camera()
        self.lock_pan = self.lock_tilt = True
        self.hud_sel = 0
        self.hud_rep = None
        log("HUD setup on")

    def setup_key(self, code: int) -> None:
        if code == HAT_LEFT:                     # D-pad left: finish
            self.hud_setup = False
            self.lock_pan, self.lock_tilt = self.pre_setup_locks
            self.hud_rep = None
            log("HUD setup off")
            return
        n = len(HUD_HANDLES) if self.hud_page() == "lines" else len(HUD_ITEMS)
        if code in (HAT_UP, HAT_DOWN):
            self.hud_sel = (self.hud_sel + (1 if code == HAT_DOWN else -1)) % n
        elif code == BTN_START:                  # Options / Start: your lines <-> measured
            self.hud["guide"] = "measured" if self.hud_page() == "lines" else "lines"
            self.hud_sel = 0
            save_json(HUD_FILE, self.hud)
        elif code in (BTN_LB, BTN_RB) and self.hud_page() == "measured":
            self.hud_adjust(1 if code == BTN_RB else -1)
            self.hud_rep = (code, time.monotonic() + 0.5)

    # --- head-centre calibration mode (from the full menu, L1 + R1 together)
    def start_calib(self) -> None:
        self.calib_mode = True
        self.menu, self.combo_wait = None, False
        self.parked = True
        self.calib_prev = (dict(self.calib), self.pan, self.tilt, self.lock_pan, self.lock_tilt)
        self.lock_pan = self.lock_tilt = False
        log("head centre calibration: start")

    def calib_key(self, code: int) -> None:
        if code == BTN_A:                        # Cross: save where the head points now as its centre
            self.calib_mode = False
            self.lock_pan, self.lock_tilt = self.calib_prev[3], self.calib_prev[4]
            self.set_centre()
        elif code == BTN_X:                      # Square: back to the servo's own centre (calibration cleared)
            self.calib = {}
            save_calib(self.calib)
            self.centre_camera()
            log("head centre calibration: cleared")
        elif code == BTN_B:                      # Circle: cancel, put everything back
            prev, self.pan, self.tilt, self.lock_pan, self.lock_tilt = self.calib_prev
            self.calib = prev
            save_calib(self.calib)
            self.calib_mode = False
            self.update_camera(force=True)
            log("head centre calibration: cancelled")

    def driving_source(self) -> Source:
        srcs = [s for s in (self.local, self.remote) if s is not None]
        return max(srcs, key=lambda s: s.last_active)

    def tick(self, dt: float) -> None:
        a = self.driving_source().axes
        rx, ry = stick(a[ABS_RX]), stick(a[ABS_RY])
        look = trigger(a[ABS_RT]) - trigger(a[ABS_LT])     # triggers pan the head (right = R2)
        now = time.monotonic()
        if self.beep_off_at and now >= self.beep_off_at:
            self.beep_off_at = 0.0
            if not self.horn:
                self.send("CMD_BUZZER#0")
        if not self.lock_pan:
            self.pan = max(PAN_RANGE[0], min(PAN_RANGE[1], self.pan + (look if INVERT_PAN else -look) * CAM_RATE * dt))
        if not self.lock_tilt:
            self.tilt = max(TILT_RANGE[0], min(TILT_RANGE[1], self.tilt + (ry if INVERT_TILT else -ry) * CAM_RATE * dt))
        if not self.low_power:
            self.update_camera()                 # (in low power the head's servos are released)
        self.check_power(now, a)
        if self.hud_setup and self.hud_page() == "lines":
            hx, hy = stick(a[ABS_LX]), stick(a[ABS_LY])
            fx, fy = stick(a[ABS_RX]), stick(a[ABS_RY])   # the right stick: fine (about a tenth of the speed)
            if hx or hy or fx or fy:             # the left stick moves the selected handle (curved: fine when light)
                k = HANDLE_SPEED * dt
                self.move_handle((curve(hx) * k * 3 if abs(hx) > 0.9 else hx * abs(hx) * k) + fx * k * 0.08,
                                 (curve(hy) * k * 3 if abs(hy) > 0.9 else hy * abs(hy) * k) + fy * k * 0.08)
            elif getattr(self, "hud_dirty", False):
                self.hud_dirty = False
                save_json(HUD_FILE, self.hud)    # saved when the stick is let go
        if self.hud_rep and now >= self.hud_rep[1]:
            self.hud_adjust(1 if self.hud_rep[0] == BTN_RB else -1)
            self.hud_rep = (self.hud_rep[0], now + 0.12)
        self.poll_sensors(now)
        turn = strafe = 0.0
        if self.parked or self.hud_setup or self.calib_mode or self.menu == "full" or self.low_power:
            duties = (0, 0, 0, 0)
        else:
            fwd, strafe = drive_stick(a[ABS_LX], a[ABS_LY])
            turn = curve(rx)                                # right stick left / right turns the car
            duties = mix(fwd, strafe, turn, GEARS[self.gear], self.factor)
        # The hub's image stabilisation lets sideways motion through while the car turns or strafes (told at once).
        turning = not (self.parked or self.hud_setup or self.calib_mode or self.menu == "full" or self.low_power) \
            and (abs(turn) > 0.02 or abs(strafe) > 0.02)
        if turning != self.turning:
            self.turning = turning
            self.next_status = 0.0
        self.send("CMD_MOTOR#%d#%d#%d#%d" % duties)

    # --- HUD setup
    def hud_page(self) -> str:
        return self.hud.get("guide", "lines")

    def hud_lines(self) -> dict:
        lines = {k: (list(v) if isinstance(v, list) else v) for k, v in HUD_LINES_DEFAULT.items()}
        lines.update(self.hud.get("lines", {}))
        return lines

    def move_handle(self, dx: float, dy: float) -> None:
        key = HUD_HANDLES[self.hud_sel][0]
        lines = self.hud_lines()
        if key == "clear":
            lines["clear"] = round(min(1.0, max(0.0, lines["clear"] + dy)), 4)
        else:
            x, y = lines[key]
            lines[key] = [round(min(1.0, max(0.0, x + dx)), 4), round(min(1.0, max(0.0, y + dy)), 4)]
        self.hud["lines"] = lines
        self.hud_dirty = True

    def hud_adjust(self, direction: int) -> None:
        key, step, _ = HUD_ITEMS[self.hud_sel]
        # A value not set yet starts from the hub's default: the hub sends it back in the status it shows, so here
        # an unset value is adjusted as an offset the hub adds ("delta"), which avoids needing the defaults here.
        cur = self.hud.get(key)
        if cur is None:
            self.hud.setdefault("delta", {})
            self.hud["delta"][key] = round(self.hud["delta"].get(key, 0.0) + direction * step, 4)
        else:
            self.hud[key] = round(cur + direction * step, 4)
        save_json(HUD_FILE, self.hud)

    # --- sensors and the hub's overlay
    def poll_sensors(self, now: float) -> None:
        if now >= self.next_power:
            self.next_power = now + 5.0
            self.send("CMD_POWER")
        if now >= self.next_sonic:
            self.next_sonic = now + 0.55           # the server answers CMD_SONIC at most every 0.5 s
            self.send("CMD_SONIC")
        try:
            self.rx += self.sock.recv(4096, socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError):
            pass
        *lines, self.rx = self.rx.split(b"\n")
        for line in lines:
            parts = line.decode(errors="replace").strip().split("#")
            try:
                if parts[0] == "CMD_POWER":
                    self.battery = float(parts[1])
                elif parts[0] == "CMD_MODE" and len(parts) > 2 and parts[1] == "3":
                    d = float(parts[2])
                    self.dist = d if d > 0 else None
            except (ValueError, IndexError):
                pass

    def send_status(self, now: float) -> None:
        if not self.hub or now < self.next_status:
            return
        self.next_status = now + (0.2 if self.sock else 1.0)
        cp, ct = self.centre()
        st = {"v": 1, "connected": self.sock is not None, "battery": self.battery, "dist": self.dist,
              "pan": round((self.pan - cp) * (1 if INVERT_PAN else -1), 1), "tilt": round(self.tilt - ct, 1),
              "lock_pan": self.lock_pan, "lock_tilt": self.lock_tilt, "help": self.menu == "quick",
              "menu": None if self.menu != "full" else {"sel": self.menu_sel, "page": self.menu_page,
                                                         "combo_wait": self.combo_wait, "items": self.menu_items()},
              "calib_mode": self.calib_mode,
              "power": {"low": self.low_power, "off_in": self.off_in(time.monotonic()),
                        "low_min": self.power.get("low_min", 5), "off_min": self.power.get("off_min", 60)},
              "calib": bool(self.calib.get("on") and "pan" in self.calib), "calib_set": "pan" in self.calib,
              "gear": self.gear + 1, "gears": len(GEARS), "parked": self.parked, "stab": bool(self.hud.get("stab")),
              "turning": self.turning,
              "rec_seq": self.rec_seq, "replay_seq": self.replay_seq, "boot": self.boot,
              "driver": self.driving_source().name if self.sock else None,
              "hud": {"setup": self.hud_setup, "guide": self.hud_page(), "visible": self.hud_visible,
                      "sel": (HUD_HANDLES if self.hud_page() == "lines" else HUD_ITEMS)[
                          min(self.hud_sel, (len(HUD_HANDLES) if self.hud_page() == "lines" else len(HUD_ITEMS)) - 1)][0],
                      "items": [[k, l] for k, _, l in HUD_ITEMS], "handles": [list(h) for h in HUD_HANDLES],
                      "lines": self.hud_lines(), "delta": self.hud.get("delta", {})}}
        try:
            self.status_sock.sendto(json.dumps(st).encode(), (self.hub, STATUS_PORT))
        except OSError:
            pass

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
            self.send_status(now)
            if (self.parked or self.sock is None) and updated():
                self.disconnect()
                reload()


def load_json(path: str) -> dict:
    try:
        with open(path) as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def save_json(path: str, d: dict) -> None:
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            json.dump(d, f)
    except OSError as e:
        log("couldn't save", path, e)


def load_calib() -> dict:
    try:
        with open(CALIB_FILE) as f:
            c = json.load(f)
        return {"pan": int(c["pan"]), "tilt": int(c["tilt"]), "on": bool(c.get("on", True))} if "pan" in c else {}
    except (OSError, ValueError, KeyError, TypeError):
        return {}


def save_calib(c: dict) -> None:
    try:
        os.makedirs(os.path.dirname(CALIB_FILE), exist_ok=True)
        with open(CALIB_FILE, "w") as f:
            json.dump(c, f)
    except OSError as e:
        log("couldn't save the head centre:", e)


def main() -> None:
    host = sys.argv[1] if len(sys.argv) > 1 else own_ip()
    Driver(host).run()


if __name__ == "__main__":
    main()
