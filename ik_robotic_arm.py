"""
Dynamixel AX-18A arm (Protocol 1.0, U2D2) - smooth keyboard end-effector control
with inverse kinematics (Windows).  v2.1 (soft start/stop: see SMOOTH_TAU)

Install:  py -m pip install dynamixel-sdk

Arm layout
  ID1 = base yaw (vertical axis)          ID2 = shoulder pitch, H0 above the yaw plane
  ID3 = elbow pitch, L1 from ID2          ID4 = wrist pitch, L2 from ID3
  ID5 = end-effector servo, its shaft is L3 from ID4's shaft (controlled point)
Coordinates (mm): origin = ID1 shaft on the vertical axis, X forward, Y left, Z up.

Keys - HOLD them to move (the arm moves while the key is down):
  W / S        X forward / back          A / D        Y left / right
  UP / DOWN    Z up / down               F / U / B    tool orientation: F = face forward, U = face upward, B = face downward
  [ / ]        fine tilt of the tool up / down
  , / .        turn the ID5 end-effector servo
  + / -        faster / slower (end-effector speed in mm/s)
  H  go to the home pose (do this first)      C  calibrate (once)
  V  view positions       X  free the arm (torque OFF)
  SPACE  EMERGENCY STOP   Q  quit (torque OFF - support the arm first!)
NOTE: the movement keys are read globally, so keep THIS window focused.

  py arm_ik_control.py          live (falls back to dry run if no port)
  py arm_ik_control.py --dry    dry run, moves nothing
  py arm_ik_control.py --test   math + motion-smoothness test, no hardware
"""
import json
import math
import os
import random
import sys
import time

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

# ---------------------------- CONFIG ---------------------------------------
PORT = "COM7"
BAUD = 57600
ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_TOOL = 1, 2, 3, 4, 5
ARM_IDS = [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST]   # joints solved by the IK
ALL_IDS = ARM_IDS + [ID_TOOL]

H0, L1, L2, L3 = 69.0, 80.0, 55.0, 95.0      # mm (see layout above)

Q_LIMITS = {ID_BASE: (-150, 150), ID_SHOULDER: (-120, 120),
            ID_ELBOW: (-150, 150), ID_WRIST: (-150, 150)}   # degrees; tighten to your real mechanical limits

TABLE_Z = -74.0          # table surface relative to the ID1 shaft plane
TABLE_MARGIN = 8.0
BASE_KEEPOUT_R = 60.0
KEEPOUT_Z = 5.0
MIN_R = 15.0

HOME_XYZ = (200.0, 0.0, 100.0)
HOME_TILT = 90.0         # 90 = tool horizontal, 180 = pointing down, 0 = up
ORIENTATIONS = {         # key: (tilt in degrees from vertical-up, name)
    "f": (90.0, "FORWARD (horizontal)"),
    "u": (0.0, "UPWARD"),
    "b": (180.0, "DOWNWARD"),
}
MOVE_DPS = 45.0          # deg/s for the joint-space moves (home / orientation change)

# --- motion feel ---
JOG_SPEED = 40.0         # mm/s end-effector speed (+ / - change it)
JOG_SPEED_STEP = 10.0
JOG_SPEED_MIN, JOG_SPEED_MAX = 10.0, 150.0
TILT_RATE = 30.0         # deg/s while [ or ] is held
TOOL_RATE = 150.0        # servo units/s for the ID5 servo while , or . is held
SMOOTH_TAU = 0.15        # s  softness: bigger = gentler start/stop (0 = off). Try 0.1 .. 0.3
ACCEL = 120.0            # mm/s^2   hard cap on end-effector acceleration
TILT_ACCEL = 100.0       # deg/s^2
MAX_JOINT_DPS = 100.0    # no joint may be asked to turn faster than this
LEAD = 0.10              # s: goal is kept this far ahead so the servo never stops between updates
SPEED_GAIN = 1.0         # servo speed limit = exactly the speed the joint needs (keeps joints in proportion)
SPEED_MIN = 0            # (a computed speed is never below 1, because 0 = max speed on Dynamixel!)
HOLD_SPEED = 40
TOOL_SPEED = 100
LOOP_TIME = 0.02         # 50 updates per second

LOAD_LIMIT = 900
OVERLOAD_SAMPLES = 4
LOAD_PERIOD = 0.5        # s, ONE servo is read per period (reads are slow on USB)
CAL_FILE = "arm_calibration.json"
LAYOUT = "base1-shoulder2-elbow3-wrist4-tool5"   # guards against an old calibration file
# ---------------------------------------------------------------------------

DEG_PER_UNIT = 300.0 / 1023.0
UNITS_PER_SEC_PER_SPEED = 2.27       # AX: 1 speed unit = 0.111 rpm = ~2.27 units/s
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_PRESENT_POSITION = 36

ZERO = {i: 512 for i in ALL_IDS}
SIGN = {i: 1 for i in ALL_IDS}


# ------------------------- kinematics (no hardware) ------------------------
def norm(a):
    """Wrap degrees to (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def fk(q):
    """q = [yaw, q1, q2, q3] in degrees. Pitch angles are from vertical-up,
    positive = leaning forward; q2, q3 are relative to the previous link.
        a1 = q1, a2 = q1+q2, a3 = q1+q2+q3          (absolute tilt of each link)
        r = L1 sin a1 + L2 sin a2 + L3 sin a3
        z = H0 + L1 cos a1 + L2 cos a2 + L3 cos a3
        x = r cos(yaw), y = r sin(yaw)"""
    yaw, q1, q2, q3 = q
    r, z, out = 0.0, H0, []
    for length, a in ((L1, q1), (L2, q1 + q2), (L3, q1 + q2 + q3)):
        r += length * math.sin(math.radians(a))
        z += length * math.cos(math.radians(a))
        out.append((r, z))
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return {n: (r * cy, r * sy, z) for n, (r, z) in zip(("elbow", "wrist", "tip"), out)}


def ik_all(x, y, z, tilt):
    """All IK solutions (elbow-up first) for the ID5 shaft at (x, y, z) with the last
    link tilted 'tilt' degrees from vertical-up.  Returns (list_of_q, None) or (None, why).
        yaw = atan2(y, x),  r = sqrt(x^2 + y^2)
        wrist point:  wr = r - L3 sin(tilt),  wz = z - H0 - L3 cos(tilt)
        d = sqrt(wr^2 + wz^2),  cos(delta) = (L1^2 + d^2 - L2^2) / (2 L1 d)
        a1 = atan2(wr, wz) +/- delta,   a2 = atan2(wr - L1 sin a1, wz - L1 cos a1)
        q1 = a1,  q2 = a2 - a1,  q3 = tilt - a2"""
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
    return ZERO[jid] + SIGN[jid] * q / DEG_PER_UNIT          # float


def units_to_q(jid, u):
    return SIGN[jid] * (u - ZERO[jid]) * DEG_PER_UNIT


def excess(jid, val):
    """How many degrees a joint is beyond its allowed range (0 if inside)."""
    lo, hi = Q_LIMITS[jid]
    return max(lo - val, val - hi, 0.0)


def check_pose(q, prev=None):
    """None if the pose is safe, otherwise the reason it is refused.
    A joint that is already outside its limit (e.g. the arm starts folded) may still
    move, as long as it does not go FURTHER outside: this lets it work its way back in."""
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
    """IK + safety for target p = [x, y, z, tilt]. Of the safe solutions, take the one
    closest to prev_q so the arm never flips between elbow-up and elbow-down."""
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
    """Joint angle range (deg) that the servo's 0..1023 range allows with the current calibration."""
    a, b = units_to_q(jid, 0), units_to_q(jid, 1023)
    return min(a, b), max(a, b)


def unit_limits(jid):
    a, b = (q_to_units(jid, v) for v in Q_LIMITS[jid])
    return max(0.0, min(a, b)), min(1023.0, max(a, b))


def ease(x):
    return x * x * x * (x * (6 * x - 15) + 10)


# --------------------------- motion generator ------------------------------
class Jogger:
    """Turns held-key velocities into smooth, synchronized joint goals.
    Every update: ramp the Cartesian velocity (no jerks), step the target, solve the
    IK, then give EVERY joint a servo speed proportional to how far it must move in
    this step - so all joints move together and the tip follows a straight line."""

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
        self.f1 = [0.0] * 4                       # first smoothing stage
        self.held = False

    def _goals(self, u_new, dt):
        out = {}
        for k, jid in enumerate(ARM_IDS):
            rate = (u_new[k] - self.u[k]) / dt                      # units/s
            lo, hi = unit_limits(jid)
            goal = max(lo, min(hi, u_new[k] + rate * LEAD))
            spd = abs(rate) / UNITS_PER_SEC_PER_SPEED * SPEED_GAIN + SPEED_MIN
            out[jid] = (int(round(goal)), int(max(1, min(1023, round(spd)))))
        return out

    def hold_goals(self):
        return {j: (int(round(u)), HOLD_SPEED) for j, u in zip(ARM_IDS, self.u)}

    def update(self, dt, vdes):
        """vdes = [vx, vy, vz, vtilt]. Returns {id: (goal, speed)} or None (nothing to send)."""
        acc = (ACCEL, ACCEL, ACCEL, TILT_ACCEL)
        a = 1.0 if SMOOTH_TAU <= 0 else dt / (SMOOTH_TAU + dt)
        for k in range(4):
            # two cascaded low-pass stages = an S-shaped velocity curve (gentle start AND stop)
            self.f1[k] += a * (vdes[k] - self.f1[k])
            want = self.v[k] + a * (self.f1[k] - self.v[k])
            step = acc[k] * dt
            self.v[k] += max(-step, min(step, want - self.v[k]))
            if vdes[k] == 0 and abs(self.v[k]) < 0.05 and abs(self.f1[k]) < 0.05:
                self.v[k] = self.f1[k] = 0.0          # settled
        if not any(vdes) and not any(abs(v) > 1e-6 for v in self.v):
            if self.held:
                return None
            self.held = True
            return self.hold_goals()
        self.held = False

        trial = [self.p[k] + self.v[k] * dt for k in range(4)]
        q, why = solve(trial, self.q)
        if q is None:                                  # slide along the boundary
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
        if worst > MAX_JOINT_DPS:                      # near a singularity: slow down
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
    """goals: {id: (position, speed)} for ALL servos -> one sync-write packet."""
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
    """Make the motion generator start from where the arm really is."""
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
    pos = read_positions()
    if len(pos) == len(ALL_IDS):
        send_goals({i: (pos[i], 50) for i in ALL_IDS})
        resync(jog)
    print(f"\n*** {reason} ***")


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
    print("Hold it STRAIGHT UP (all links vertical, like Figure 2), base facing the")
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
    print(f"Saved {CAL_FILE}. Press H to move to the home pose.\n")


# --------------------------------- keys ------------------------------------
VK = {"w": 0x57, "s": 0x53, "a": 0x41, "d": 0x44, "up": 0x26, "down": 0x28,
      "[": 0xDB, "]": 0xDD, ",": 0xBC, ".": 0xBE, "space": 0x20}


def held(name):
    return bool(user32 and user32.GetAsyncKeyState(VK[name]) & 0x8000)


def command_keys():
    keys = []
    while msvcrt.kbhit():
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            msvcrt.getwch()
        else:
            keys.append(ch.lower())
    return keys


def desired_velocity():
    d = [(held("w") - held("s")), (held("a") - held("d")), (held("up") - held("down"))]
    mag = math.sqrt(sum(c * c for c in d))
    v = [c / mag * jog_speed for c in d] if mag else [0.0, 0.0, 0.0]
    v.append((held("]") - held("[")) * TILT_RATE)
    return v


def joint_path_clear(q0, q1):
    """None if a straight joint-space path q0 -> q1 is safe, else the reason."""
    dq = [b - a for a, b in zip(q0, q1)]                   # direct: joints can't wrap around
    prev = list(q0)
    for i in range(21):
        qs = [a + d * i / 20 for a, d in zip(q0, dq)]
        w = check_pose(qs, prev)
        prev = qs
        if w:
            return w
    return None


def joint_move(jog, q1):
    """Smooth joint-space move; every joint starts and stops together. SPACE aborts."""
    q0 = list(jog.q)
    dq = [b - a for a, b in zip(q0, q1)]
    dur = max(1.0, max(abs(d) for d in dq) / MOVE_DPS * 1.9)
    t0 = last = time.perf_counter()
    while True:
        now = time.perf_counter()
        if held("space"):
            freeze(jog, "EMERGENCY STOP - arm holding position")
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
    q1, why = solve(target, None)                          # canonical (elbow-up) home pose first
    if q1 is not None:
        why = joint_path_clear(jog.q, q1)
    if q1 is None or why:                                  # otherwise the configuration closest to now
        q1, why2 = solve(target, jog.q)
        if q1 is None:
            print(f"\nHome pose refused: {why2}")
            return
        why = joint_path_clear(jog.q, q1)
    if why:
        print(f"\nPath to home is not clear: {why}")
        return
    print("\nMoving to home... (SPACE = stop)")
    if joint_move(jog, q1):
        print("At home.")


def orientation_candidates(p, tilt, prev_q):
    """Reachable poses for a new tool tilt, best first.  Each orientation has a different
    reachable envelope (and the arm folds the opposite way for UP and DOWN), so the tip may
    have to shift.  Cost = how far the tip moves + how far the joints turn + a penalty for
    awkward poses (shoulder leaning backward behind the base)."""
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
                awkward = max(0.0, -q[1] - 10.0) * 8.0                       # shoulder leaning backward
                awkward += sum(max(0.0, abs(v) - 110.0) for v in q[1:]) * 8.0  # joint close to its limit
                awkward += max(0.0, -q[2]) * 1.5                             # mild: prefer elbow-up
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
                  + "  (SPACE = stop)")
            joint_move(jog, q)
            return
    print(f"\nTool facing {name}: no safe path from the current pose. Press H, then try again.")


def main():
    global DRY, port, packet, jog_speed, tool_goal
    if "--test" in sys.argv:
        self_test()
        return
    if msvcrt is None:
        raise SystemExit("This program needs Windows. Use --test to check the math.")
    DRY = "--dry" in sys.argv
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
        ctypes.windll.winmm.timeBeginPeriod(1)             # 1 ms timer -> steady 50 Hz loop
    except Exception:
        pass
    print(__doc__)
    jog = Jogger([0, 0, 0, 0])
    if not resync(jog):
        raise SystemExit("Could not read the servos.")
    out = [f"ID{i} {q:.0f}" for i, q in zip(ARM_IDS, jog.q)]
    print("Start pose (deg): " + "   ".join(out))
    print("Usable range with this calibration (deg): " + "   ".join(
        f"ID{i} {usable_range(i)[0]:.0f}..{usable_range(i)[1]:.0f}" for i in ARM_IDS))
    for i in ARM_IDS:
        lo, hi = usable_range(i)
        if lo > -60 or hi < 60:
            print(f"[WARN] ID{i} can only turn {lo:.0f}..{hi:.0f} deg from its zero. If the arm was NOT "
                  f"straight up when you calibrated, press C and redo it.")
    if any(excess(i, q) > 0 for i, q in zip(ARM_IDS, jog.q)):
        print("[NOTE] A joint starts outside its limit (arm folded?). It may move back in,")
        print("       but not further out. If that looks wrong, re-run calibration (C).")
    print("Press H to go to the home pose.\n")

    last = time.perf_counter()
    last_status = last_load = last_warn = 0.0
    load_idx = overload = 0
    prev_space = False
    try:
        while True:
            now = time.perf_counter()
            dt = min(now - last, 0.06)
            last = now

            space = held("space")
            if space and not prev_space:
                freeze(jog, "EMERGENCY STOP - arm holding position")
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
                elif k in ORIENTATIONS:
                    if not DRY and not calibrated:
                        print("\nCalibrate first (press C).")
                    elif ensure_torque(jog):
                        set_orientation(jog, k)
                        last = time.perf_counter()
                elif k == "x":
                    torque_all(False)
                    print("\nArm is FREE. Move it by hand; any move key re-locks it.")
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

            vdes = desired_velocity()
            tool_dir = held(".") - held(",")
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
            out = jog.update(dt, vdes)
            if out is None and tool_dir:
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
                print(f"X {jog.p[0]:6.1f}  Y {jog.p[1]:6.1f}  Z {jog.p[2]:6.1f} | tilt "
                      f"{jog.p[3]:5.1f} | {jog_speed:.0f} mm/s | {'DRY' if DRY else 'LIVE'}   ",
                      end="\r", flush=True)

            time.sleep(max(0.0, LOOP_TIME - (time.perf_counter() - now)))
    finally:
        if not DRY:
            torque_all(False)
            port.closePort()


# ------------------------------- self test ---------------------------------
class ServoSim:
    """Crude AX-18A model: moves toward the goal at the commanded moving speed."""

    def __init__(self, q):
        self.pos = {j: q_to_units(j, v) for j, v in zip(ARM_IDS, q)}
        self.goal = dict(self.pos)
        self.spd = {j: 1 for j in ARM_IDS}

    def command(self, goals):
        for j, (g, s) in goals.items():
            self.goal[j], self.spd[j] = g, max(1, s)

    def step(self, dt):
        for j in ARM_IDS:
            d = self.goal[j] - self.pos[j]
            m = self.spd[j] * UNITS_PER_SEC_PER_SPEED * dt
            self.pos[j] += max(-m, min(m, d))

    def tip(self):
        return fk([units_to_q(j, self.pos[j]) for j in ARM_IDS])["tip"]


def simulate(mode, direction, speed, duration=1.2):
    q0, _ = solve(list(HOME_XYZ) + [HOME_TILT], None)
    sim, jog = ServoSim(q0), Jogger(q0)
    start = fk(q0)["tip"]
    mag = math.sqrt(sum(c * c for c in direction))
    dvec = [c / mag for c in direction]
    p = [start[0], start[1], start[2], HOME_TILT]
    q_prev, trace = q0, []
    dt_sim, next_ctrl, t = 0.001, 0.0, 0.0
    old_period = 1 / 30                                   # OS key-repeat rate
    while t < duration:
        if mode == "new" and t >= next_ctrl:
            out = jog.update(LOOP_TIME, [c * speed for c in dvec] + [0.0])
            if out:
                sim.command(out)
            next_ctrl += LOOP_TIME
        elif mode == "old" and t >= next_ctrl:            # v1: step per key event, same speed for all joints
            p = [p[k] + (dvec[k] * speed * old_period if k < 3 else 0) for k in range(4)]
            qn, _ = solve(p, q_prev)
            if qn:
                q_prev = qn
                sim.command({j: (int(round(q_to_units(j, v))), 100) for j, v in zip(ARM_IDS, qn)})
            next_ctrl += old_period
        sim.step(dt_sim)
        t += dt_sim
        if round(t / 0.01) * 0.01 - t < dt_sim / 2 and int(round(t * 1000)) % 10 == 0:
            trace.append(sim.tip())
    dev = 0.0
    for pt in trace:                                       # distance from the ideal straight line
        v = [pt[k] - start[k] for k in range(3)]
        along = sum(v[k] * dvec[k] for k in range(3))
        dev = max(dev, math.sqrt(max(0.0, sum(c * c for c in v) - along * along)))
    sp = [math.dist(trace[i], trace[i - 1]) / 0.01 for i in range(1, len(trace))]
    mid = sp[int(len(sp) * 0.4):int(len(sp) * 0.9)]
    mean = sum(mid) / len(mid)
    cv = math.sqrt(sum((s - mean) ** 2 for s in mid) / len(mid)) / mean * 100
    return dev, mean, cv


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
        err = min(math.dist(fk(s)["tip"], tip) for s in sols)
        worst, ok = max(worst, err), ok + 1
    print(f"IK round trip: {ok} poses solved, worst position error {worst:.6f} mm")
    q, why = solve(list(HOME_XYZ) + [HOME_TILT], None)
    print("Home pose q =", [round(v, 1) for v in q] if q else why)
    saved = dict(ZERO)                                    # zero offsets implied by a real folded start
    ZERO.update({1: 454, 2: 860, 3: 8, 4: 470})
    q_fold = [101.0, -116.0, 160.0, -3.0]                 # pose read from the real log
    for name, v in (("up", [0, 0, 40, 0]), ("+X", [40, 0, 0, 0]), ("left", [0, 40, 0, 0])):
        jg = Jogger(q_fold)
        moved = sum(1 for _ in range(50) if jg.update(LOOP_TIME, v + [0.0] * (4 - len(v))))
        print(f"Folded start (shoulder -116, elbow +160), jog {name}: accepted {moved}/50 ticks")
    ZERO.update(saved)
    print("\nStraight-line test, hold S + UP (tip moves back and up), 60 mm/s:")
    print(f"{'method':<22}{'max deviation':>15}{'mean speed':>13}{'speed jitter':>14}")
    for mode, label in (("old", "v1 (step per key)"), ("new", "v2 (smooth)")):
        dev, mean, cv = simulate(mode, (-1, 0, 1), 60.0)
        print(f"{label:<22}{dev:>12.2f} mm{mean:>10.1f} mm/s{cv:>12.1f} %")


if __name__ == "__main__":
    main()
