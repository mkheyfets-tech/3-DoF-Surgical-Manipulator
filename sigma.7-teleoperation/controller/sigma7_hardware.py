from contextlib import closing, contextmanager
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, GroupSyncWrite, COMM_SUCCESS

# Hardware
PORT = "/dev/cu.usbserial-FT1YEYSC"
BAUD = 57600
MOTORS = {
    "Yaw": 2,
    "Pitch_1": 4,
    "Pitch_2": 5,
}

# Flip to -1 if a motor spins backwards
SIGN = {
    "Yaw": 1,
    "Pitch_1": 1,
    "Pitch_2": -1,
}

SDK_READER = Path(__file__).resolve().parent.parent / "sigma7" / "sdk_reader"

# Dynamixel addresses
DRIVE_MODE = 10
MODE = 11
TORQUE = 64
POS_D_GAIN = 80
POS_I_GAIN = 82
POS_P_GAIN = 84
FF_GAIN = 90
ACCELERATION = 108
VELOCITY = 112
GOAL = 116
PRESENT_POSITION = 132

# Calibrated home counts and gear ratios
HOME_COUNTS = {
    2: 3440,
    4: 3397,
    5: 3342,
}
GEAR_RATIO = {
    2: 3.0,
    4: 2.0,
    5: 2.0,
}

# PID and feedforward gains
P_GAIN = 700
I_GAIN = 300
D_GAIN = 300
FF1_GAIN = 100

# Profile speeds
TELEOP_VEL = 120
TELEOP_ACCEL = 50
HOME_VEL = 40
HOME_ACCEL = 10

# Loop timing and deadband
LOOP_MS = 20
MIN_STEP_COUNTS = 1

# Math and safety
COUNTS_PER_DEG = 4096.0 / 360.0
MAX_DEG = 55.0

# Sigma 7 geometry & default hand-motion gains
DESK_ANGLE = math.radians(143.0)
DEFAULT_PITCH_GAIN = 0.30   # deg per mm of hand motion (15 deg / 50 mm)
DEFAULT_YAW_GAIN = 0.30     # deg per mm of hand motion (15 deg / 50 mm)
DEFAULT_INS_GAIN = 1.00     # mm of insertion per mm of vertical hand motion
L_CRANK = 0.08125
HOME = 0.317
MIN = 0.127  # 190 mm max insertion from HOME
MAX = 0.317

# Virtual haptic wall at workspace limits
WALL_STIFFNESS = 300.0   # N/m
WALL_MAX_N = 3.5         # max force (N)
WALL_DEADBAND_M = 0.0015 # 1.5 mm deadband


# Adaptive smoothing filter for hand tremor
class SmoothFilter:
    def __init__(self, min_cutoff=1.5, beta=0.08, d_cutoff=1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x = None
        self.dx = 0.0

    def reset(self):
        self.x = None
        self.dx = 0.0

    def _alpha(self, cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * max(cutoff, 1e-4))
        return 1.0 / (1.0 + tau / max(dt, 1e-4))

    def filter(self, val, dt):
        if self.x is None:
            self.x = val
            self.dx = 0.0
            return val
        dx = (val - self.x) / max(dt, 1e-4)
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx += a_d * (dx - self.dx)
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        a = self._alpha(cutoff, dt)
        self.x += a * (val - self.x)
        return self.x


# Interface to sdk_reader subprocess
class Sigma7:
    def __init__(self):
        self.latest = None
        self.latest_t = 0.0
        self.error = None
        self.proc = subprocess.Popen(
            [str(SDK_READER), "--gravity"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        os.set_blocking(self.proc.stdin.fileno(), False)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            for line in self.proc.stdout:
                packet = json.loads(line)
                pos = packet["position"]
                if len(pos) != 3 or not all(math.isfinite(v) for v in pos):
                    raise ValueError("Invalid sigma.7 pose")
                self.latest = pos
                self.latest_t = time.monotonic()
            self.error = self.proc.stderr.read().strip() or "sdk_reader stopped"
        except Exception as exc:
            self.error = str(exc)

    def get_pos(self):
        if self.error:
            raise RuntimeError(self.error)
        if self.latest is None or (time.monotonic() - self.latest_t) > 0.25:
            raise RuntimeError("No fresh Sigma7 data")
        return self.latest

    def wait_ready(self):
        deadline = time.monotonic() + 2.0
        while self.latest is None and not self.error and time.monotonic() < deadline:
            time.sleep(0.01)
        self.get_pos()

    def set_force(self, fx=0.0, fy=0.0, fz=0.0):
        if self.proc.poll() is not None:
            return
        try:
            os.write(self.proc.stdin.fileno(), f"{fx:.3f} {fy:.3f} {fz:.3f}\n".encode())
        except (BlockingIOError, OSError):
            pass

    def close(self):
        self.set_force(0.0, 0.0, 0.0)
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()


# Controls all 3 Dynamixel motors
class MotorLine:
    def __init__(self, motor_ids):
        self.ids = list(motor_ids)
        self.port = PortHandler(PORT)
        self.pkt = PacketHandler(2.0)
        self.torque_on = False
        self.port_open = False
        self.closed = False
        self.home_counts = {}
        self.last_targets = {}
        self._profile = None
        self.sync_read = GroupSyncRead(self.port, self.pkt, PRESENT_POSITION, 4)
        self.sync_goal = GroupSyncWrite(self.port, self.pkt, GOAL, 4)

    def check(self, res, err):
        if res != COMM_SUCCESS:
            raise RuntimeError(self.pkt.getTxRxResult(res))
        if err != 0:
            raise RuntimeError(self.pkt.getRxPacketError(err))

    def _write_retry(self, fn, *args, retries=3):
        res, err = COMM_SUCCESS, 0
        for attempt in range(retries):
            res, err = fn(self.port, *args)
            if res == COMM_SUCCESS and err == 0:
                return
            self.port.clearPort()
            if attempt + 1 < retries:
                time.sleep(0.005)
        self.check(res, err)

    def connect(self, check_pose):
        if not self.port.openPort():
            raise RuntimeError("Could not open USB port")
        self.port_open = True
        if not self.port.setBaudRate(BAUD):
            raise RuntimeError("Could not set baud rate")

        for m_id in self.ids:
            self._write_retry(self.pkt.write1ByteTxRx, m_id, TORQUE, 0)
            self._write_retry(self.pkt.write1ByteTxRx, m_id, MODE, 4)

            cur_drive, res, err = self.pkt.read1ByteTxRx(self.port, m_id, DRIVE_MODE)
            self.check(res, err)
            if cur_drive & 0x04:
                self._write_retry(self.pkt.write1ByteTxRx, m_id, DRIVE_MODE, cur_drive & ~0x04)

            pos = self.read_counts(m_id)
            diff = ((HOME_COUNTS[m_id] - pos + 2048) % 4096) - 2048
            self.home_counts[m_id] = pos + diff
            self.last_targets[m_id] = pos

            self._write_retry(self.pkt.write2ByteTxRx, m_id, POS_D_GAIN, D_GAIN)
            self._write_retry(self.pkt.write2ByteTxRx, m_id, POS_I_GAIN, I_GAIN)
            self._write_retry(self.pkt.write2ByteTxRx, m_id, POS_P_GAIN, P_GAIN)
            self._write_retry(self.pkt.write2ByteTxRx, m_id, FF_GAIN, FF1_GAIN)
            self._write_retry(self.pkt.write4ByteTxRx, m_id, ACCELERATION, TELEOP_ACCEL)
            self._write_retry(self.pkt.write4ByteTxRx, m_id, VELOCITY, TELEOP_VEL)
            self._write_retry(self.pkt.write4ByteTxRx, m_id, GOAL, pos & 0xFFFFFFFF)
            self.sync_read.addParam(m_id)
            print(f"Motor {m_id} ready at {pos} counts (home = {self.home_counts[m_id]})")

        self._profile = (TELEOP_VEL, TELEOP_ACCEL)
        check_pose()
        self.set_torque(True)

    def set_profile(self, vel, acc):
        if self._profile == (vel, acc):
            return
        for m_id in self.ids:
            self._write_retry(self.pkt.write4ByteTxRx, m_id, ACCELERATION, acc)
            self._write_retry(self.pkt.write4ByteTxRx, m_id, VELOCITY, vel)
        self._profile = (vel, acc)

    def read_counts(self, m_id):
        for attempt in range(3):
            pos, res, err = self.pkt.read4ByteTxRx(self.port, m_id, PRESENT_POSITION)
            if res == COMM_SUCCESS and err == 0:
                if pos >= 2**31:
                    pos -= 2**32
                return pos
            self.port.clearPort()
            if attempt + 1 < 3:
                time.sleep(0.005)
        self.check(res, err)
        return 0

    def read_all_deg(self):
        grouped = self.sync_read.txRxPacket() == COMM_SUCCESS
        angles = {}
        for name, motor_id in MOTORS.items():
            if grouped and self.sync_read.isAvailable(motor_id, PRESENT_POSITION, 4):
                count = self.sync_read.getData(motor_id, PRESENT_POSITION, 4)
                if count >= 2**31:
                    count -= 2**32
            else:
                count = self.read_counts(motor_id)
            angles[name] = (count - self.home_counts[motor_id]) / (COUNTS_PER_DEG * GEAR_RATIO[motor_id])
        return angles

    def set_torque(self, enable):
        self.torque_on = False
        errors = []
        for motor_id in self.ids:
            try:
                self._write_retry(self.pkt.write1ByteTxRx, motor_id, TORQUE, int(enable))
            except Exception as exc:
                errors.append(f"ID {motor_id}: {exc}")
                if enable:
                    break
        if errors:
            if enable:
                self.set_torque(False)
            raise RuntimeError("Torque write failed for " + ", ".join(errors))
        self.torque_on = enable

    # Stop motion and hold current position with torque on
    def hold(self):
        for motor_id in self.ids:
            try:
                pos = self.read_counts(motor_id)
                self._write_retry(self.pkt.write4ByteTxRx, motor_id, GOAL, pos & 0xFFFFFFFF)
                self.last_targets[motor_id] = pos
            except Exception as exc:
                print(f"Hold glitch on ID {motor_id} (keeping torque ON): {exc}", flush=True)
        return self.commanded_pose()

    def commanded_pose(self):
        angles = {
            name: (self.last_targets[mid] - self.home_counts[mid]) / (COUNTS_PER_DEG * GEAR_RATIO[mid])
            for name, mid in MOTORS.items()
        }
        return joints_to_state(angles)

    def move_all_deg(self, deg_by_id, force=False):
        targets = {}
        changed = force
        for m_id, deg in deg_by_id.items():
            deg = max(-MAX_DEG, min(MAX_DEG, deg))
            target = int(round(self.home_counts[m_id] + deg * COUNTS_PER_DEG * GEAR_RATIO[m_id]))
            targets[m_id] = target
            if abs(target - self.last_targets.get(m_id, target)) >= MIN_STEP_COUNTS:
                changed = True

        if not changed:
            return self.commanded_pose()

        self.sync_goal.clearParam()
        for m_id, target in targets.items():
            param = list(target.to_bytes(4, byteorder="little", signed=True))
            if not self.sync_goal.addParam(m_id, param):
                raise RuntimeError(f"GroupSyncWrite addParam failed for ID {m_id}")
        res = self.sync_goal.txPacket()
        if res != COMM_SUCCESS:
            raise RuntimeError(self.pkt.getTxRxResult(res))
        # Wait for sync-write packet to finish sending
        time.sleep(0.005)
        self.last_targets.update(targets)
        return self.commanded_pose()

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.port_open or getattr(self.port, "is_open", False):
            try:
                self.set_torque(False)
            finally:
                self.port.closePort()
                self.port_open = False


# Convert Sigma.7 hand deltas into pitch, yaw, and insertion
def get_hand_deltas(pos, ref, pitch_gain=DEFAULT_PITCH_GAIN, yaw_gain=DEFAULT_YAW_GAIN, ins_gain=DEFAULT_INS_GAIN):
    dx = pos[0] - ref[0]
    dy = pos[1] - ref[1]
    dz = pos[2] - ref[2]

    ca = math.cos(DESK_ANGLE)
    sa = math.sin(DESK_ANGLE)
    x_desk = ca * dx + sa * dy
    y_desk = -sa * dx + ca * dy

    pitch = math.radians(x_desk * 1000.0 * pitch_gain)
    yaw = math.radians(y_desk * 1000.0 * yaw_gain)
    ins_dz = dz * ins_gain
    return pitch, yaw, ins_dz


def get_half_angle(d):
    d = max(MIN, min(MAX, d))
    val = max(-1.0, min(1.0, d / (4.0 * L_CRANK)))
    return math.acos(val)


def get_motor_angles(pitch, yaw, d):
    dh = get_half_angle(d) - get_half_angle(HOME)
    y_deg = SIGN["Yaw"] * math.degrees(yaw)
    p1_deg = SIGN["Pitch_1"] * math.degrees(pitch - dh)
    p2_deg = SIGN["Pitch_2"] * math.degrees(pitch + dh)
    return y_deg, p1_deg, p2_deg


def joints_to_state(joint_deg):
    yaw = math.radians(SIGN["Yaw"] * joint_deg["Yaw"])
    u1 = SIGN["Pitch_1"] * joint_deg["Pitch_1"]
    u2 = SIGN["Pitch_2"] * joint_deg["Pitch_2"]
    pitch = math.radians(0.5 * (u1 + u2))
    dh = math.radians(0.5 * (u2 - u1))
    h = get_half_angle(HOME) + dh
    d = max(MIN, min(MAX, 4.0 * L_CRANK * math.cos(h)))
    return pitch, yaw, d


def _deadband(val, band=WALL_DEADBAND_M):
    if abs(val) <= band:
        return 0.0
    return math.copysign(abs(val) - band, val)


# Compute 3D haptic wall force when target exceeds limits
def compute_wall_force(des_pose, lim_pose, pitch_gain, yaw_gain, ins_gain):
    pitch_des, yaw_des, d_des = des_pose
    pitch_lim, yaw_lim, d_lim = lim_pose

    ox_desk = _deadband(math.degrees(pitch_des - pitch_lim) / (1000.0 * max(pitch_gain, 1e-3)))
    oy_desk = _deadband(math.degrees(yaw_des - yaw_lim) / (1000.0 * max(yaw_gain, 1e-3)))
    oz = _deadband((d_des - d_lim) / max(ins_gain, 1e-3))

    fx_desk = -WALL_STIFFNESS * ox_desk
    fy_desk = -WALL_STIFFNESS * oy_desk
    fz = -WALL_STIFFNESS * oz

    ca, sa = math.cos(DESK_ANGLE), math.sin(DESK_ANGLE)
    fx = ca * fx_desk - sa * fy_desk
    fy = sa * fx_desk + ca * fy_desk

    mag = math.sqrt(fx * fx + fy * fy + fz * fz)
    if mag > WALL_MAX_N:
        scale = WALL_MAX_N / mag
        fx, fy, fz = fx * scale, fy * scale, fz * scale
    return fx, fy, fz


@contextmanager
def connected_devices():
    with closing(Sigma7()) as sigma:
        sigma.wait_ready()
        with closing(MotorLine(MOTORS.values())) as line:
            line.connect(sigma.get_pos)
            yield line, sigma
