"""
Dynamixel AX-18A arm (Protocol 1.0, U2D2 on a COM port) - end-effector control with the KEYBOARD and/or a
BLUETOOTH GAMEPAD paired to the laptop (Windows).  Both work at the same time.  Inverse kinematics + smooth motion.

Install:  py -m pip install dynamixel-sdk pygame-ce        (pygame is optional: without it only the keyboard works)

Arm layout
  ID1 = base yaw, ID2 = shoulder pitch (H0 above the yaw plane), ID3 = elbow (L1 from ID2),
  ID4 = wrist (L2 from ID3), ID5 = end-effector servo (its shaft is L3 from ID4).
Coordinates (mm): origin = ID1 shaft on the vertical axis, X forward, Y left, Z up.

GAMEPAD
  right stick  Y / X      = end-effector X / Y   (stick up = forward, stick right = to the right)
  left  stick  Y          = end-effector Z       (stick up = up)        left stick X is NOT used
  D-pad left / right      = end-effector servo (ID5) - / +
  D-pad up / down         = end-effector orientation (tool tilt, continuous while held)
  EMERGENCY STOP / HOME / SLOWER / FASTER = buttons set by BTN_ESTOP / BTN_HOME / BTN_SLOWER / BTN_FASTER
  Sticks that do not rest at exactly 0 are handled: the stick centre is measured automatically when the pad
  connects (keep your hands OFF the sticks for a second) and a dead zone with hysteresis ignores small
  deflections.  Press Z to measure the centre again.

KEYBOARD (HOLD the keys, the arm moves while a key is down; keep THIS window focused):
  W / S  X forward / back      A / D  Y left / right      UP / DOWN  Z up / down
  [ / ]  fine tilt of the tool   , / .  turn the ID5 servo     F / U / B  tool faces forward / up / down
  + / -  faster / slower         H  home       C  calibrate (once)      V  view positions
  Z  re-measure the stick centre   X  free the arm (torque OFF)   SPACE  EMERGENCY STOP   Q  quit (torque OFF)
NOTE: the movement keys are read globally, so typing in another window also moves the arm.

  py arm_ik_keyboard_gamepad.py               keyboard + gamepad (falls back to dry run if no COM port)
  py arm_ik_keyboard_gamepad.py --dry         dry run, moves nothing
  py arm_ik_keyboard_gamepad.py --no-pad      keyboard only
  py arm_ik_keyboard_gamepad.py --pad-debug   show raw + processed stick values / hat / buttons, no arm needed
  py arm_ik_keyboard_gamepad.py --test        math + mapping + dead-zone test, no hardware
"""
import json
import math
import os
import random
import sys
import time

# SDL settings must be set BEFORE pygame is imported.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")   # keep reading the pad when this window is not focused
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")                    # no window needed
os.environ.setdefault("SDL_JOYSTICK_HIDAPI", "0")                    # generic HID numbering (button n = HID button n)
os.environ.setdefault("SDL_XINPUT_ENABLED", "0")                     # XInput would limit the pad to ~10 buttons
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

try:
    import msvcrt
    import ctypes
    user32 = ctypes.windll.user32
except (ImportError, AttributeError):
    msvcrt = user32 = None
try:
    from dynamixel_sdk import (PortHandler, PacketHandler, GroupSyncWrite,
                               COMM_SUCCESS, DXL_LOBYTE, DXL_HIBYTE)
    HAVE_SDK = True
except ImportError:
    HAVE_SDK = False
try:
    import pygame
    HAVE_PYGAME = True
except ImportError:
    HAVE_PYGAME = False

# ---------------------------- CONFIG ---------------------------------------
PORT = "COM7"
BAUD = 57600
ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_TOOL = 1, 2, 3, 4, 5
ARM_IDS = [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST]
ALL_IDS = ARM_IDS + [ID_TOOL]

H0, L1, L2, L3 = 69.0, 80.0, 55.0, 95.0      # mm

Q_LIMITS = {ID_BASE: (-150, 150), ID_SHOULDER: (-120, 120),
            ID_ELBOW: (-150, 150), ID_WRIST: (-150, 150)}   # degrees; tighten to your real mechanical limits

TABLE_Z = -74.0
TABLE_MARGIN = 8.0
BASE_KEEPOUT_R = 60.0
KEEPOUT_Z = 5.0
MIN_R = 15.0

HOME_XYZ = (200.0, 0.0, 100.0)
HOME_TILT = 90.0         # 90 = tool horizontal, 180 = pointing down, 0 = up
ORIENTATIONS = {"f": (90.0, "FORWARD (horizontal)"), "u": (0.0, "UPWARD"), "b": (180.0, "DOWNWARD")}
MOVE_DPS = 45.0

# --- gamepad ---------------------------------------------------------------
PAD_NAME_MATCH = ""            # use the first pad whose name contains this text ("" = any pad)
BTN_ESTOP = 3                  # emergency stop = torque free   (1-based button numbers, see --pad-debug)
BTN_HOME = 4                   # go home
BTN_SLOWER = 5                 # slower
BTN_FASTER = 6                 # faster
# SDL axis INDEXES (0-based). For the ESP32 pad seen so far: left stick = a0,a1, right stick = a2 (X), a5 (Y);
# a3, a4, a6, a7 rest at -1 (triggers / sliders) and must NOT be used. Check with --pad-debug.
AXIS_LY = 1                    # left stick vertical    -> Z
AXIS_RX = 2                    # right stick horizontal -> Y
AXIS_RY = 5                    # right stick vertical   -> X
INVERT_LY = INVERT_RX = INVERT_RY = False
# Dead zone for sticks that never rest at exactly 0 (all values are fractions of full stick travel, 0..1):
STICK_ENGAGE = 0.25            # the stick must go beyond this (after centre correction) before the arm moves
STICK_RELEASE = 0.18           # once moving, it only stops when the stick falls below this (hysteresis)
STICK_FILTER = 0.35            # smoothing of the raw stick values (1 = none, smaller = smoother, ~0.2..0.5)
AUTO_ZERO_ON_CONNECT = True    # measure the real stick centre when the pad connects (sticks must be untouched)
ZERO_TIME = 0.8                # s, how long the centre is measured
ZERO_MAX_SPREAD = 0.12         # if the sticks move more than this while measuring, the measurement is rejected
DPAD_UP_TILT_DIR = -1          # D-pad UP changes tilt by this sign (-1 = tool turns toward UPWARD); flip if reversed
DPAD_RIGHT_TOOL_DIR = +1       # D-pad RIGHT moves the ID5 servo in this direction; flip if reversed

# --- motion feel ---
JOG_SPEED = 40.0
JOG_SPEED_STEP = 10.0
JOG_SPEED_MIN, JOG_SPEED_MAX = 10.0, 150.0
TILT_RATE = 30.0         # deg/s while D-pad up/down is held
TOOL_RATE = 150.0        # servo units/s for ID5 while D-pad left/right is held
SMOOTH_TAU = 0.15
ACCEL = 120.0
TILT_ACCEL = 100.0
MAX_JOINT_DPS = 100.0
LEAD = 0.10
SPEED_GAIN = 1.0
SPEED_MIN = 0
HOLD_SPEED = 40
TOOL_SPEED = 100
LOOP_TIME = 0.02

LOAD_LIMIT = 900
OVERLOAD_SAMPLES = 4
LOAD_PERIOD = 0.5
CAL_FILE = "arm_calibration.json"
LAYOUT = "base1-shoulder2-elbow3-wrist4-tool5"
# ---------------------------------------------------------------------------

DEG_PER_UNIT = 300.0 / 1023.0
UNITS_PER_SEC_PER_SPEED = 2.27
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_PRESENT_POSITION = 36

ZERO = {i: 512 for i in ALL_IDS}
SIGN = {i: 1 for i in ALL_IDS}


# ------------------------- kinematics (no hardware) ------------------------
def norm(a):
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def fk(q):
    yaw, q1, q2, q3 = q
    r, z, out = 0.0, H0, []
    for length, a in ((L1, q1), (L2, q1 + q2), (L3, q1 + q2 + q3)):
        r += length * math.sin(math.radians(a))
        z += length * math.cos(math.radians(a))
        out.append((r, z))
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return {n: (r * cy, r * sy, z) for n, (r, z) in zip(("elbow", "wrist", "tip"), out)}


def ik_all(x, y, z, tilt):
    r = math.hypot(x, y)
    if r < MIN_R:
        return None, "too close to the base axis"
    yaw = math.degrees(math.atan2(y, x))
    t = math.radians(tilt)
    wr = r - L3 * math.sin(t)
    wz = z - H0 - L3 * math.cos(t)
    d = math.hypot(wr, wz)
    if d > L1 + L2 - 1e-6:
        return None, "out of reach"
    if d < abs(L1 - L2) + 1e-6:
        return None, "too close to the shoulder"
    delta = math.acos(max(-1.0, min(1.0, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))))
    beta = math.atan2(wr, wz)
    sols = []
    for a1 in sorted((beta - delta, beta + delta), key=lambda a: -math.cos(a)):
        a2 = math.atan2(wr - L1 * math.sin(a1), wz - L1 * math.cos(a1))
        sols.append([yaw, norm(math.degrees(a1)), norm(math.degrees(a2 - a1)),
                     norm(tilt - math.degrees(a2))])
    return sols, None


def q_to_units(jid, q):
    return ZERO[jid] + SIGN[jid] * q / DEG_PER_UNIT


def units_to_q(jid, u):
    return SIGN[jid] * (u - ZERO[jid]) * DEG_PER_UNIT


def excess(jid, val):
    lo, hi = Q_LIMITS[jid]
    return max(lo - val, val - hi, 0.0)


def check_pose(q, prev=None):
    for k, (jid, val) in enumerate(zip(ARM_IDS, q)):
        ex = excess(jid, val)
        if ex > 0 and not (prev is not None and ex <= excess(jid, prev[k]) + 1e-6):
            lo, hi = Q_LIMITS[jid]
            return f"joint ID{jid} limit ({val:.0f} deg, allowed {lo} to {hi})"
        if not 0 <= q_to_units(jid, val) <= 1023:
            return f"joint ID{jid} is beyond the servo's range ({val:.0f} deg)"
    for name, (x, y, z) in fk(q).items():
        if z < TABLE_Z + TABLE_MARGIN:
            return f"{name} would hit the table"
        if math.hypot(x, y) < BASE_KEEPOUT_R and z < KEEPOUT_Z:
            return f"{name} would hit the base"
    return None


def solve(p, prev_q):
    cands, why = ik_all(*p)
    if not cands:
        return None, why

    def dist(q):
        return 0.0 if prev_q is None else sum(abs(a - b) for a, b in zip(q, prev_q))

    good, bad = [], []
    for q in cands:
        w = check_pose(q, prev_q)
        if w is None:
            good.append(q)
        else:
            bad.append((dist(q), w))
    if not good:
        return None, min(bad)[1]
    return min(good, key=dist), None


def usable_range(jid):
    a, b = units_to_q(jid, 0), units_to_q(jid, 1023)
    return min(a, b), max(a, b)


def unit_limits(jid):
    a, b = (q_to_units(jid, v) for v in Q_LIMITS[jid])
    return max(0.0, min(a, b)), min(1023.0, max(a, b))


def ease(x):
    return x * x * x * (x * (6 * x - 15) + 10)


# --------------------------- motion generator ------------------------------
class Jogger:
    """Smooth, synchronized joint goals from end-effector velocities (see arm_ik_control.py)."""

    def __init__(self, q):
        self.v = [0.0] * 4
        self.f1 = [0.0] * 4
        self.refusal = None
        self.set_from_q(q)

    def set_from_q(self, q):
        tip = fk(q)["tip"]
        self.p = [tip[0], tip[1], tip[2], q[1] + q[2] + q[3]]
        self.q = list(q)
        self.u = [q_to_units(j, v) for j, v in zip(ARM_IDS, q)]
        self.v = [0.0] * 4
        self.f1 = [0.0] * 4
        self.held = False

    def _goals(self, u_new, dt):
        out = {}
        for k, jid in enumerate(ARM_IDS):
            rate = (u_new[k] - self.u[k]) / dt
            lo, hi = unit_limits(jid)
            goal = max(lo, min(hi, u_new[k] + rate * LEAD))
            spd = abs(rate) / UNITS_PER_SEC_PER_SPEED * SPEED_GAIN + SPEED_MIN
            out[jid] = (int(round(goal)), int(max(1, min(1023, round(spd)))))
        return out

    def hold_goals(self):
        return {j: (int(round(u)), HOLD_SPEED) for j, u in zip(ARM_IDS, self.u)}

    def update(self, dt, vdes):
        acc = (ACCEL, ACCEL, ACCEL, TILT_ACCEL)
        a = 1.0 if SMOOTH_TAU <= 0 else dt / (SMOOTH_TAU + dt)
        for k in range(4):
            self.f1[k] += a * (vdes[k] - self.f1[k])
            want = self.v[k] + a * (self.f1[k] - self.v[k])
            step = acc[k] * dt
            self.v[k] += max(-step, min(step, want - self.v[k]))
            if vdes[k] == 0 and abs(self.v[k]) < 0.05 and abs(self.f1[k]) < 0.05:
                self.v[k] = self.f1[k] = 0.0
        if not any(vdes) and not any(abs(v) > 1e-6 for v in self.v):
            if self.held:
                return None
            self.held = True
            return self.hold_goals()
        self.held = False

        trial = [self.p[k] + self.v[k] * dt for k in range(4)]
        q, why = solve(trial, self.q)
        if q is None:
            p, q = list(self.p), self.q
            moved = False
            for k in range(4):
                t = list(p)
                t[k] += self.v[k] * dt
                qq, w = solve(t, q)
                if qq is None:
                    self.v[k] = self.f1[k] = 0.0
                    why = w
                else:
                    p, q, moved = t, qq, True
            if not moved:
                self.refusal = why
                return None
            trial = p
        u_new = [q_to_units(j, v) for j, v in zip(ARM_IDS, q)]

        worst = max(abs(a - b) for a, b in zip(u_new, self.u)) / dt * DEG_PER_UNIT
        if worst > MAX_JOINT_DPS:
            s = MAX_JOINT_DPS / worst
            trial = [self.p[k] + (trial[k] - self.p[k]) * s for k in range(4)]
            self.v = [v * s for v in self.v]
            self.f1 = [v * s for v in self.f1]
            q, why = solve(trial, self.q)
            if q is None:
                self.refusal = why
                return None
            u_new = [q_to_units(j, v) for j, v in zip(ARM_IDS, q)]

        goals = self._goals(u_new, dt)
        self.p, self.q, self.u = trial, q, u_new
        self.refusal = None
        return goals


# ------------------------------- gamepad -----------------------------------
PAD_ON = False                 # set in main(): pad enabled and pygame available


class Axis:
    """One stick axis: smoothing -> centre correction -> dead zone with hysteresis."""

    def __init__(self):
        self.center = 0.0
        self.f = None
        self.on = False

    def reset(self):
        self.f = None
        self.on = False

    def value(self, raw, invert=False):
        self.f = raw if self.f is None else self.f + STICK_FILTER * (raw - self.f)
        d = self.f - self.center
        span = (1.0 - self.center) if d >= 0 else (1.0 + self.center)   # each side scaled to reach +-1
        v = d / span if span > 0.2 else 0.0
        v = max(-1.0, min(1.0, v))
        if invert:
            v = -v
        a = abs(v)
        if a < (STICK_RELEASE if self.on else STICK_ENGAGE):
            self.on = False
            return 0.0
        self.on = True
        out = (a - STICK_RELEASE) / (1.0 - STICK_RELEASE)
        return out if v > 0 else -out


class Pad:
    """Bluetooth gamepad through pygame/SDL. Buttons are 1-based (button n = SDL index n-1)."""

    def __init__(self):
        self.js = None
        self.connected = self.was_connected = False
        self.cur, self.prev = set(), set()
        self.ly = self.rx = self.ry = 0.0              # processed sticks, -1..1
        self.hat = (0, 0)
        self.raw_axes, self.nbuttons = [], 0
        self.a_ly, self.a_rx, self.a_ry = Axis(), Axis(), Axis()
        self.zeroing = False
        self.zero_t0 = 0.0
        self.zero_buf = {}

    # -- stick centre measurement ---------------------------------------
    def request_zero(self):
        if self.js is None:
            return
        self.zeroing = True
        self.zero_t0 = time.time()
        self.zero_buf = {"ly": [], "rx": [], "ry": []}
        print("\n[PAD] measuring the stick centre - keep your hands OFF the sticks ...")

    def _finish_zero(self):
        self.zeroing = False
        ok = True
        for buf in self.zero_buf.values():
            if len(buf) < 5 or max(buf) - min(buf) > ZERO_MAX_SPREAD or abs(sum(buf) / len(buf)) > 0.6:
                ok = False
        if ok:
            for key, axis in (("ly", self.a_ly), ("rx", self.a_rx), ("ry", self.a_ry)):
                axis.center = sum(self.zero_buf[key]) / len(self.zero_buf[key])
            print(f"[PAD] stick centres: left-Y {self.a_ly.center:+.2f}  right-X {self.a_rx.center:+.2f}  "
                  f"right-Y {self.a_ry.center:+.2f}")
        else:
            print("[PAD] the sticks were not still (or an axis number is wrong) - centre NOT updated. "
                  "Release the sticks and press Z.")
        for axis in (self.a_ly, self.a_rx, self.a_ry):
            axis.reset()

    # -- connection -----------------------------------------------------
    def _open(self, index):
        try:
            js = pygame.joystick.Joystick(index)
            name = js.get_name()
            if PAD_NAME_MATCH and PAD_NAME_MATCH.lower() not in name.lower():
                return
            self.js = js
            self.nbuttons = js.get_numbuttons()
            print(f"\n[PAD] connected: {name}  ({js.get_numaxes()} axes, {self.nbuttons} buttons, "
                  f"{js.get_numhats()} hat(s))")
            top = max(BTN_ESTOP, BTN_HOME, BTN_SLOWER, BTN_FASTER)
            if self.nbuttons < top:
                print(f"[PAD][WARN] the pad only exposes {self.nbuttons} buttons - buttons up to {top} are needed.")
            self.cur, self.prev = set(), set()
            for axis in (self.a_ly, self.a_rx, self.a_ry):
                axis.reset()
            if AUTO_ZERO_ON_CONNECT:
                self.request_zero()
        except pygame.error as e:
            print(f"[PAD] could not open the pad: {e}")
            self.js = None

    def _close(self):
        if self.js is not None:
            print("\n[PAD] disconnected")
        self.js = None
        self.zeroing = False
        self.cur, self.prev = set(), set()
        self.ly = self.rx = self.ry = 0.0
        self.hat = (0, 0)
        self.raw_axes = []

    def scan(self):
        for i in range(pygame.joystick.get_count()):
            if self.js is None:
                self._open(i)

    # -- reading ----------------------------------------------------------
    def poll(self):
        """Call every loop: handles plug/unplug events and reads the current state."""
        self.was_connected = self.connected
        for e in pygame.event.get():
            if e.type == pygame.JOYDEVICEADDED and self.js is None:
                self._open(e.device_index)
            elif e.type == pygame.JOYDEVICEREMOVED and self.js is not None \
                    and e.instance_id == self.js.get_instance_id():
                self._close()
        self.connected = self.js is not None
        self.prev = self.cur
        self.cur = set()
        if self.js is None:
            return
        try:
            js = self.js
            n_ax = js.get_numaxes()
            self.raw_axes = [js.get_axis(i) for i in range(n_ax)]
            raw = lambda i: self.raw_axes[i] if 0 <= i < n_ax else 0.0
            if self.zeroing:
                self.zero_buf["ly"].append(raw(AXIS_LY))
                self.zero_buf["rx"].append(raw(AXIS_RX))
                self.zero_buf["ry"].append(raw(AXIS_RY))
                self.ly = self.rx = self.ry = 0.0
                if time.time() - self.zero_t0 >= ZERO_TIME:
                    self._finish_zero()
            else:
                self.ly = self.a_ly.value(raw(AXIS_LY), INVERT_LY)
                self.rx = self.a_rx.value(raw(AXIS_RX), INVERT_RX)
                self.ry = self.a_ry.value(raw(AXIS_RY), INVERT_RY)
            self.hat = js.get_hat(0) if js.get_numhats() > 0 else (0, 0)
            self.cur = {i + 1 for i in range(js.get_numbuttons()) if js.get_button(i)}
        except pygame.error:
            self._close()
            self.connected = False
        if self.connected and not self.was_connected:
            self.prev = set(self.cur)                      # no phantom button edges right after connecting

    def pressed(self, n):
        return n in self.cur

    def rising(self, n):
        return n in self.cur and n not in self.prev


PAD = Pad()


def desired_velocity(pad):
    """Keyboard + gamepad added together.  X: W/S or right stick Y.  Y: A/D or right stick X.
    Z: UP/DOWN or left stick Y.  Tilt: [ / ] or D-pad up/down."""
    d = [held("w") - held("s") - pad.ry,
         held("a") - held("d") - pad.rx,
         held("up") - held("down") - pad.ly]
    mag = math.sqrt(sum(c * c for c in d))
    scale = 1.0 / mag if mag > 1.0 else 1.0        # diagonal travel never exceeds the set speed
    v = [c * scale * jog_speed for c in d]
    tilt = (held("]") - held("[")) + pad.hat[1] * DPAD_UP_TILT_DIR
    v.append(max(-1.0, min(1.0, tilt)) * TILT_RATE)
    return v


def tool_direction(pad):
    """, / . or D-pad left / right."""
    t = (held(".") - held(",")) + pad.hat[0] * DPAD_RIGHT_TOOL_DIR
    return max(-1, min(1, t))


# ------------------------------ hardware -----------------------------------
DRY = False
SIM = {}
port = packet = None
torque_on = False
calibrated = False
jog_speed = JOG_SPEED
tool_goal = 512.0


def check(result, error, what):
    if result != COMM_SUCCESS:
        print(f"[ERR] {what}: {packet.getTxRxResult(result)}")
        return False
    if error != 0:
        print(f"[ERR] {what}: {packet.getRxPacketError(error)}")
        return False
    return True


def read_positions():
    if DRY:
        return dict(SIM)
    pos = {}
    for i in ALL_IDS:
        val, r, e = packet.read2ByteTxRx(port, i, ADDR_PRESENT_POSITION)
        if check(r, e, f"read ID {i}"):
            pos[i] = val
    return pos


def read_load(servo_id):
    data, r, e = packet.readTxRx(port, servo_id, ADDR_PRESENT_POSITION, 6)
    if r != COMM_SUCCESS or e != 0 or len(data) < 6:
        return None
    return (data[4] | (data[5] << 8)) & 0x3FF


def clamp(v):
    return max(0, min(1023, int(round(v))))


def send_goals(goals):
    if DRY:
        SIM.update({i: g[0] for i, g in goals.items()})
        return True
    gsw = GroupSyncWrite(port, packet, ADDR_GOAL_POSITION, 4)
    for i in ALL_IDS:
        p, sp = clamp(goals[i][0]), max(1, min(1023, int(goals[i][1])))
        if not gsw.addParam(i, [DXL_LOBYTE(p), DXL_HIBYTE(p), DXL_LOBYTE(sp), DXL_HIBYTE(sp)]):
            gsw.clearParam()
            return False
    r = gsw.txPacket()
    gsw.clearParam()
    return r == COMM_SUCCESS


def torque_all(enable):
    global torque_on
    if not DRY:
        r = packet.write1ByteTxOnly(port, 254, ADDR_TORQUE_ENABLE, 1 if enable else 0)
        if r != COMM_SUCCESS:
            for i in ALL_IDS:
                packet.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 1 if enable else 0)
    torque_on = enable


def pose_from_servos(pos):
    return [units_to_q(i, pos[i]) for i in ARM_IDS]


def resync(jog):
    global tool_goal
    pos = read_positions()
    if len(pos) != len(ALL_IDS):
        return False
    jog.set_from_q(pose_from_servos(pos))
    tool_goal = float(pos[ID_TOOL])
    return True


def ensure_torque(jog):
    if torque_on or DRY:
        return True
    if not resync(jog):
        print("Could not read every servo.")
        return False
    pos = read_positions()
    send_goals({i: (pos[i], 50) for i in ALL_IDS})     # hold the pose BEFORE torque: no jerk
    torque_all(True)
    return True


def full_goals(arm_goals):
    g = dict(arm_goals)
    g[ID_TOOL] = (tool_goal, TOOL_SPEED)
    return g


def freeze(jog, reason):
    """Hold the arm where it is (used for overload / gamepad loss)."""
    pos = read_positions()
    if len(pos) == len(ALL_IDS):
        send_goals({i: (pos[i], 50) for i in ALL_IDS})
        resync(jog)
    print(f"\n*** {reason} ***")


def estop_free(jog, reason):
    """EMERGENCY STOP: torque OFF on every servo. The arm goes limp and may sag."""
    global torque_on
    for _ in range(3):                                  # repeat: a stop must not be lost
        torque_all(False)
    torque_on = False
    jog.v = [0.0] * 4
    jog.f1 = [0.0] * 4
    print(f"\n*** {reason} ***")
    print("    Torque OFF: the arm is FREE and may sag. Move a stick or the D-pad to re-lock it.")


# ----------------------------- calibration ---------------------------------
def load_calibration():
    global calibrated
    if not os.path.exists(CAL_FILE):
        return
    with open(CAL_FILE) as f:
        raw = json.load(f)
    if raw.get("layout") != LAYOUT:
        print("[NOTE] The calibration file is from a different servo-ID layout - ignoring it.")
        return
    for i in ALL_IDS:
        ZERO[i] = int(raw["zero"][str(i)])
        SIGN[i] = int(raw["sign"][str(i)])
    calibrated = True


def calibrate():
    torque_all(False)
    print("\nCALIBRATION. The arm is now FREE (torque off) - support it.")
    print("Hold it STRAIGHT UP (all links vertical), base facing the")
    input("direction you want to call FORWARD (+X). Press Enter... ")
    zero = read_positions()
    if len(zero) != len(ALL_IDS):
        print("Could not read every servo. Calibration cancelled.")
        return
    prompts = {
        ID_BASE: "Turn the BASE a little COUNTER-CLOCKWISE (seen from above)",
        ID_SHOULDER: f"Lean the WHOLE ARM FORWARD a little at the shoulder (ID{ID_SHOULDER})",
        ID_ELBOW: f"Bend the ID{ID_ELBOW} joint FORWARD a little (the part above it leans forward)",
        ID_WRIST: f"Bend the ID{ID_WRIST} joint FORWARD a little (the part above it leans forward)",
    }
    sign = {ID_TOOL: 1}
    for jid in ARM_IDS:
        while True:
            input(f"ID{jid}: {prompts[jid]}, then press Enter... ")
            diff = read_positions().get(jid, zero[jid]) - zero[jid]
            if abs(diff) >= 15:
                break
            print("  Moved too little to tell - try a bigger movement.")
        sign[jid] = 1 if diff > 0 else -1
        print(f"  ID{jid}: sign {sign[jid]:+d}")
        input("  Return it to the straight-up pose, then press Enter... ")
    with open(CAL_FILE, "w") as f:
        json.dump({"layout": LAYOUT, "zero": {str(i): zero[i] for i in ALL_IDS},
                   "sign": {str(i): sign[i] for i in ALL_IDS}}, f, indent=2)
    load_calibration()
    print(f"Saved {CAL_FILE}. Press button {BTN_HOME} (or H) to move to the home pose.\n")


# ------------------------------- keyboard ----------------------------------
VK = {"w": 0x57, "s": 0x53, "a": 0x41, "d": 0x44, "up": 0x26, "down": 0x28,
      "[": 0xDB, "]": 0xDD, ",": 0xBC, ".": 0xBE, "space": 0x20}


def held(name):
    return bool(user32 and user32.GetAsyncKeyState(VK[name]) & 0x8000)


def space_held():
    return held("space")


def command_keys():
    keys = []
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            msvcrt.getwch()
        else:
            keys.append(ch.lower())
    return keys


def abort_requested():
    """Used inside long moves: gamepad e-stop button (held) or SPACE."""
    if PAD_ON:
        PAD.poll()
    return PAD.pressed(BTN_ESTOP) or space_held()


# ------------------------------- motions -----------------------------------
def joint_path_clear(q0, q1):
    dq = [b - a for a, b in zip(q0, q1)]
    prev = list(q0)
    for i in range(21):
        qs = [a + d * i / 20 for a, d in zip(q0, dq)]
        w = check_pose(qs, prev)
        prev = qs
        if w:
            return w
    return None


def joint_move(jog, q1):
    """Smooth joint-space move. Button 98 or SPACE aborts with an emergency stop (torque off)."""
    q0 = list(jog.q)
    dq = [b - a for a, b in zip(q0, q1)]
    dur = max(1.0, max(abs(d) for d in dq) / MOVE_DPS * 1.9)
    t0 = last = time.perf_counter()
    while True:
        now = time.perf_counter()
        if abort_requested():
            estop_free(jog, "EMERGENCY STOP during move")
            return False
        dt = max(1e-3, now - last)
        last = now
        s = ease(min(1.0, (now - t0) / dur))
        q = [a + d * s for a, d in zip(q0, dq)]
        u_new = [q_to_units(j, v) for j, v in zip(ARM_IDS, q)]
        send_goals(full_goals(jog._goals(u_new, dt)))
        jog.u, jog.q = u_new, q
        if now - t0 >= dur:
            break
        time.sleep(LOOP_TIME)
    jog.set_from_q(q1)
    return True


def go_home(jog):
    target = list(HOME_XYZ) + [HOME_TILT]
    q1, why = solve(target, None)
    if q1 is not None:
        why = joint_path_clear(jog.q, q1)
    if q1 is None or why:
        q1, why2 = solve(target, jog.q)
        if q1 is None:
            print(f"\nHome pose refused: {why2}")
            return
        why = joint_path_clear(jog.q, q1)
    if why:
        print(f"\nPath to home is not clear: {why}")
        return
    print(f"\nMoving to home... (button {BTN_ESTOP} / SPACE = stop)")
    if joint_move(jog, q1):
        print("At home.")


def orientation_candidates(p, tilt, prev_q):
    x, y, z = p[0], p[1], p[2]
    r0 = math.hypot(x, y)
    yaw = math.atan2(y, x) if r0 > 1e-6 else 0.0
    out = []
    for dz in range(-120, 121, 5):
        for dr in range(-200, 201, 5):
            r = r0 + dr
            if r < MIN_R:
                continue
            tp = [r * math.cos(yaw), r * math.sin(yaw), z + dz, tilt]
            sols, _ = ik_all(*tp)
            for q in sols or []:
                if check_pose(q, prev_q) is not None:
                    continue
                travel = sum(abs(a - b) for a, b in zip(q, prev_q))
                awkward = max(0.0, -q[1] - 10.0) * 8.0
                awkward += sum(max(0.0, abs(v) - 110.0) for v in q[1:]) * 8.0
                awkward += max(0.0, -q[2]) * 1.5
                cost = dr * dr + (1.5 * dz) ** 2 + (0.3 * travel) ** 2 + awkward ** 2
                out.append((cost, tp, q, math.sqrt(dr * dr + dz * dz)))
    out.sort(key=lambda c: c[0])
    return out


def set_orientation(jog, key):
    tilt, name = ORIENTATIONS[key]
    if abs(norm(jog.p[3] - tilt)) < 0.5:
        print(f"\nTool is already facing {name}.")
        return
    cands = orientation_candidates(jog.p, tilt, jog.q)
    if not cands:
        print(f"\nNo reachable position for a tool facing {name} near here.")
        return
    for cost, tp, q, shift in cands[:80]:
        if joint_path_clear(jog.q, q) is None:
            print(f"\nTool -> {name}" + (f"  (tip shifts ~{shift:.0f} mm to stay in reach)" if shift > 1 else "")
                  + f"  (button {BTN_ESTOP} / SPACE = stop)")
            joint_move(jog, q)
            return
    print(f"\nTool facing {name}: no safe path from the current pose. Go home first, then try again.")


# --------------------------------- main ------------------------------------
def pad_debug():
    """Shows raw and processed pad values, so axes / button numbers / dead zone can be checked. No arm needed."""
    global PAD_ON
    if not HAVE_PYGAME:
        raise SystemExit("pygame is not installed:  py -m pip install pygame-ce")
    PAD_ON = True
    pygame.init()
    pygame.joystick.init()
    print("Pad debug - Ctrl+C to quit.  Axis numbers are 0-based (AXIS_*), button numbers 1-based (BTN_*).")
    print("'out' values are what the arm sees: they must stay 0.00 while you only rest your thumbs on the sticks.\n")
    PAD.scan()
    last = 0.0
    try:
        while True:
            PAD.poll()
            now = time.time()
            if PAD.connected and now - last > 0.1:
                last = now
                ax = " ".join(f"a{i}={v:+.2f}" for i, v in enumerate(PAD.raw_axes))
                btn = " ".join(str(b) for b in sorted(PAD.cur)) or "none"
                print(f"{ax} | out LY {PAD.ly:+.2f} RX {PAD.rx:+.2f} RY {PAD.ry:+.2f} | hat {PAD.hat} | btn {btn}".ljust(150),
                      end="\r", flush=True)
            elif not PAD.connected and now - last > 1.0:
                last = now
                print("waiting for a gamepad (pair it in Windows Bluetooth settings first) ...".ljust(150), end="\r", flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        print()


def main():
    global DRY, PAD_ON, port, packet, jog_speed, tool_goal
    if "--test" in sys.argv:
        self_test()
        return
    if "--pad-debug" in sys.argv:
        pad_debug()
        return
    if msvcrt is None:
        raise SystemExit("This program needs Windows. Use --test to check the math.")
    DRY = "--dry" in sys.argv
    PAD_ON = HAVE_PYGAME and "--no-pad" not in sys.argv
    if "--no-pad" not in sys.argv and not HAVE_PYGAME:
        print("[NOTE] pygame is not installed -> keyboard only.  (py -m pip install pygame-ce)")
    if not DRY:
        if not HAVE_SDK:
            print("[WARN] dynamixel-sdk not installed -> dry run.")
            DRY = True
        else:
            port, packet = PortHandler(PORT), PacketHandler(1.0)
            if not port.openPort():
                print(f"[WARN] Could not open {PORT} -> dry run.")
                DRY = True
            else:
                port.setBaudRate(BAUD)
    load_calibration()
    if not calibrated:
        print("[NOTE] No calibration file." +
              (" Press C to calibrate before moving the real arm." if not DRY
               else " Dry run uses defaults (zero 512, sign +1)."))
    if DRY:
        SIM.update({i: ZERO[i] for i in ALL_IDS})
    try:
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass
    if PAD_ON:
        pygame.init()
        pygame.joystick.init()
        PAD.scan()
    print(__doc__)
    if PAD_ON and not PAD.connected:
        print("[PAD] no gamepad yet - pair it in Windows (Settings > Bluetooth & devices) and switch it on.")

    jog = Jogger([0, 0, 0, 0])
    if not resync(jog):
        raise SystemExit("Could not read the servos.")
    print("Start pose (deg): " + "   ".join(f"ID{i} {q:.0f}" for i, q in zip(ARM_IDS, jog.q)))
    for i in ARM_IDS:
        lo, hi = usable_range(i)
        if lo > -60 or hi < 60:
            print(f"[WARN] ID{i} can only turn {lo:.0f}..{hi:.0f} deg from its zero. If the arm was NOT "
                  f"straight up when you calibrated, press C and redo it.")
    if any(excess(i, q) > 0 for i, q in zip(ARM_IDS, jog.q)):
        print("[NOTE] A joint starts outside its limit (arm folded?). It may move back in, but not further out.")
    print(f"Press H (or gamepad button {BTN_HOME}) to go to the home pose.\n")

    last = time.perf_counter()
    last_status = last_load = last_warn = 0.0
    load_idx = overload = 0
    prev_space = False
    try:
        while True:
            now = time.perf_counter()
            dt = min(now - last, 0.06)
            last = now

            if PAD_ON:
                PAD.poll()
                if PAD.connected != PAD.was_connected:           # link came up / went down
                    if PAD.connected:
                        print("\n[PAD] ready")
                    elif torque_on:
                        freeze(jog, "GAMEPAD DISCONNECTED - arm holding position")

            space = space_held()
            if PAD.rising(BTN_ESTOP) or (space and not prev_space):
                estop_free(jog, f"EMERGENCY STOP ({'button ' + str(BTN_ESTOP) if PAD.pressed(BTN_ESTOP) else 'SPACE'})")
            prev_space = space

            for k in command_keys():
                if k == "q":
                    return
                elif k in ("+", "="):
                    jog_speed = min(JOG_SPEED_MAX, jog_speed + JOG_SPEED_STEP)
                elif k in ("-", "_"):
                    jog_speed = max(JOG_SPEED_MIN, jog_speed - JOG_SPEED_STEP)
                elif k == "c":
                    calibrate()
                    resync(jog)
                elif k == "z":
                    if PAD_ON and PAD.connected:
                        PAD.request_zero()
                    else:
                        print("\nNo gamepad connected.")
                elif k in ORIENTATIONS:
                    if not DRY and not calibrated:
                        print("\nCalibrate first (press C).")
                    elif ensure_torque(jog):
                        set_orientation(jog, k)
                        last = time.perf_counter()
                elif k == "x":
                    estop_free(jog, "Arm freed from the keyboard")
                elif k == "v":
                    pos = read_positions()
                    print("\nServos:", "  ".join(f"ID{i}: {pos[i]} ({units_to_q(i, pos[i]):.0f} deg)"
                                                for i in ALL_IDS if i in pos))
                    if len(pos) == len(ALL_IDS):
                        t = fk(pose_from_servos(pos))["tip"]
                        print(f"Tip: X {t[0]:.0f}  Y {t[1]:.0f}  Z {t[2]:.0f}")
                elif k == "h":
                    if not DRY and not calibrated:
                        print("\nCalibrate first (press C).")
                    elif ensure_torque(jog):
                        go_home(jog)
                        last = time.perf_counter()

            # ---- gamepad extra buttons ----
            if PAD.rising(BTN_SLOWER):
                jog_speed = max(JOG_SPEED_MIN, jog_speed - JOG_SPEED_STEP)
                print(f"\nSpeed {jog_speed:.0f} mm/s")
            if PAD.rising(BTN_FASTER):
                jog_speed = min(JOG_SPEED_MAX, jog_speed + JOG_SPEED_STEP)
                print(f"\nSpeed {jog_speed:.0f} mm/s")
            if PAD.rising(BTN_HOME):
                if not DRY and not calibrated:
                    print("\nCalibrate first (press C).")
                elif ensure_torque(jog):
                    go_home(jog)
                    last = time.perf_counter()

            # ---- keyboard + sticks / D-pad -> motion ----
            if PAD.pressed(BTN_ESTOP) or space:                  # no motion while a stop button is held
                vdes, tool_dir = [0.0] * 4, 0
            else:
                vdes, tool_dir = desired_velocity(PAD), tool_direction(PAD)
            if any(vdes) or tool_dir:
                if not DRY and not calibrated:
                    if now - last_warn > 1.0:
                        print("\nCalibrate first (press C).")
                        last_warn = now
                    vdes, tool_dir = [0.0] * 4, 0
                elif not ensure_torque(jog):
                    vdes, tool_dir = [0.0] * 4, 0
                    last = time.perf_counter()

            if tool_dir:
                tool_goal = max(0.0, min(1023.0, tool_goal + tool_dir * TOOL_RATE * dt))
            out = jog.update(dt, vdes) if torque_on or DRY else None
            if out is None and tool_dir and (torque_on or DRY):
                out = jog.hold_goals()
            if out is not None:
                send_goals(full_goals(out))
            if out is None and jog.refusal and now - last_warn > 1.0 and any(vdes):
                print(f"\n  Refused: {jog.refusal}")
                last_warn = now

            if not DRY and torque_on and now - last_load > LOAD_PERIOD:
                last_load = now
                load = read_load(ALL_IDS[load_idx % len(ALL_IDS)])
                load_idx += 1
                overload = overload + 1 if (load is not None and load > LOAD_LIMIT) else 0
                if overload >= OVERLOAD_SAMPLES:
                    overload = 0
                    freeze(jog, "OVERLOAD - the arm may be blocked. Holding position")

            if now - last_status > 0.2:
                last_status = now
                state = ("PAD+KEYS" if PAD.connected else "KEYS (no pad)") if PAD_ON else "KEYS"
                print(f"X {jog.p[0]:6.1f}  Y {jog.p[1]:6.1f}  Z {jog.p[2]:6.1f} | tilt "
                      f"{jog.p[3]:5.1f} | {jog_speed:.0f} mm/s | {'DRY' if DRY else 'LIVE'} | {state}   ",
                      end="\r", flush=True)

            time.sleep(max(0.0, LOOP_TIME - (time.perf_counter() - now)))
    finally:
        if not DRY:
            torque_all(False)
            port.closePort()


# ------------------------------- self test ---------------------------------
def self_test():
    random.seed(1)
    worst, ok = 0.0, 0
    for _ in range(5000):
        q = [random.uniform(-110, 110), random.uniform(-90, 90),
             random.uniform(-125, 125), random.uniform(-125, 125)]
        tip = fk(q)["tip"]
        sols, _ = ik_all(*tip, q[1] + q[2] + q[3])
        if not sols:
            continue
        worst, ok = max(worst, min(math.dist(fk(s)["tip"], tip) for s in sols)), ok + 1
    print(f"IK round trip: {ok} poses solved, worst position error {worst:.6f} mm")
    q, why = solve(list(HOME_XYZ) + [HOME_TILT], None)
    print("Home pose q =", [round(v, 1) for v in q] if q else why)

    # --- dead zone for sticks that never rest at 0 ---
    ax = Axis()
    ax.center = -0.18                                          # real resting value of this stick
    for _ in range(200):                                       # resting + jitter of +-0.06 around the centre
        assert ax.value(-0.18 + random.uniform(-0.06, 0.06)) == 0.0
    ax = Axis()
    ax.center = -0.18
    for _ in range(200):                                       # a slight push (0.20 of travel) must not move the arm
        assert ax.value(-0.18 + 0.20 * 1.18) == 0.0
    out = 0.0
    for _ in range(60):
        out = ax.value(1.0)
    assert out > 0.95, out                                     # full push reaches full speed
    out = 0.0
    for _ in range(60):
        out = ax.value(-1.0)
    assert out < -0.95, out
    ax = Axis()                                                # hysteresis: engage at 0.25, keep moving down to 0.18
    for _ in range(60):
        ax.value(0.6)
    for _ in range(60):
        out = ax.value(0.21)
    assert out > 0, out                                        # still moving at 0.21
    for _ in range(60):
        out = ax.value(0.10)
    assert out == 0.0                                          # released
    ax = Axis()
    for _ in range(60):
        out = ax.value(0.22)
    assert out == 0.0                                          # 0.22 never starts a move
    print("Dead-zone checks: OK")

    # --- mapping (no pad needed: set the Pad fields directly) ---
    p = Pad()
    p.ry, p.rx, p.ly, p.hat = -1.0, 0.0, 0.0, (0, 0)           # right stick pushed UP
    v = desired_velocity(p)
    assert v[0] > 0 and v[1] == 0 and v[2] == 0 and v[3] == 0, v
    p.ry, p.rx = 0.0, 1.0                                      # right stick pushed RIGHT
    v = desired_velocity(p)
    assert v[1] < 0 and v[0] == 0, v
    p.rx, p.ly = 0.0, -1.0                                     # left stick UP -> Z up
    v = desired_velocity(p)
    assert v[2] > 0 and v[0] == 0 and v[1] == 0, v
    p.ly, p.ry, p.rx = -1.0, -1.0, 1.0                         # diagonal: never faster than the set speed
    v = desired_velocity(p)
    assert math.sqrt(sum(c * c for c in v[:3])) <= jog_speed + 1e-9, v
    p.ly = p.ry = p.rx = 0.0
    p.hat = (1, 1)                                             # D-pad up-right
    assert tool_direction(p) == DPAD_RIGHT_TOOL_DIR and desired_velocity(p)[3] == DPAD_UP_TILT_DIR * TILT_RATE
    p.hat = (-1, -1)
    assert tool_direction(p) == -DPAD_RIGHT_TOOL_DIR and desired_velocity(p)[3] == -DPAD_UP_TILT_DIR * TILT_RATE
    p.hat = (0, 0)
    p.cur, p.prev = {BTN_ESTOP}, set()
    assert p.rising(BTN_ESTOP)
    print("Gamepad mapping checks: OK")


if __name__ == "__main__":
    main()
