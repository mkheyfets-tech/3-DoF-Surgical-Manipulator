import math
import time
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncWrite, COMM_SUCCESS

# Hardware
PORT = "/dev/cu.usbserial-FT1YEYSC"
BAUD = 57600
MOTORS = {
    "Yaw": 2,
    "Pitch_1": 4,
    "Pitch_2": 5,
}

# flip to -1 if a motor spins backwards
SIGN = {
    "Yaw": 1,
    "Pitch_1": 1,
    "Pitch_2": -1,
}

# Dynamixel addresses
DRIVE_MODE = 10        # 0 = velocity profile, 4 = time-based profile
MODE = 11
TORQUE = 64
ACCELERATION = 108
VELOCITY = 112
GOAL = 116
PRESENT_POSITION = 132

POS_P_GAIN = 84        # proportional stiffness gain
POS_I_GAIN = 82        # integral gain
POS_D_GAIN = 80        # derivative damping gain
FF_GAIN = 90           # velocity feedforward

# Math & test parameters
HOME_COUNTS = {
    2: 3440,
    4: 3397,
    5: 3342,
}
GEAR_RATIO = {
    2: 3.0,   # Yaw (ID 2)
    4: 2.0,   # Pitch_1 (ID 4)
    5: 2.0,   # Pitch_2 (ID 5)
}
COUNTS_PER_DEG = 4096.0 / 360.0
MAX_DEG = 55.0                  # safety clamp (+/- deg from start)

L_CRANK = 0.08125       # link length (m)
D_HOME = 0.317          # top-link height above RCM at max-upwards Home (m)
D_MIN, D_MAX = 0.14, 0.317

# Speed & timing
SPEED_DEG_S = 10.0      # joint speed for all motions (deg/s)
HOLD = 0.3              # pause at each end of the sweep (s)
ACCEL_MS = 500          # smooth accel/decel ramp (ms)

INSERTION = 30.0        # mm down from home before sweeping
PITCH_OFFSET = 0.0      # optional forward pitch angle held during yaw sweep (deg)
START_ANGLE = 30.0      # starting yaw angle (deg)
END_ANGLE = -30.0       # target yaw angle to sweep to (deg)
TRIALS = 10             # 10 trials CW (START -> END) + 10 trials CCW (END -> START)

# Gains 
P_GAIN = 700
I_GAIN = 300
D_GAIN = 300
FF1_GAIN = 100


# controls all active motors on one USB bus
class MotorLine:
    def __init__(self, motor_ids):
        self.ids = list(motor_ids)
        self.port = PortHandler(PORT)
        self.pkt = PacketHandler(2.0)
        self.torque_on = False
        self.home_counts = {}
        self.last_deg = {}
        self.sync_goal = GroupSyncWrite(self.port, self.pkt, GOAL, 4)
        self.orig_drive = {}
        self._last_profile = None

    # raises an error if dynamixel communication fails
    def check(self, res, err):
        if res != COMM_SUCCESS:
            raise RuntimeError(self.pkt.getTxRxResult(res))
        if err != 0:
            raise RuntimeError(self.pkt.getRxPacketError(err))

    # opens port, puts motors in mode 4, enables time-based profile + PID, aligns to HOME_COUNTS
    def connect(self):
        if not self.port.openPort():
            raise RuntimeError("cant open USB port")
        if not self.port.setBaudRate(BAUD):
            raise RuntimeError("cant set baud rate")

        for m_id in self.ids:
            self.check(*self.pkt.write1ByteTxRx(self.port, m_id, TORQUE, 0))
            self.check(*self.pkt.write1ByteTxRx(self.port, m_id, MODE, 4))

            # Enable Time-Based Profile (save Velocity-Based value to restore on exit)
            cur_drive, res, err = self.pkt.read1ByteTxRx(self.port, m_id, DRIVE_MODE)
            self.check(res, err)
            self.orig_drive[m_id] = cur_drive & ~0x04
            if not (cur_drive & 0x04):
                self.check(*self.pkt.write1ByteTxRx(self.port, m_id, DRIVE_MODE, cur_drive | 0x04))

            pos = self.read_counts(m_id)
            # Shortest-path Mode 4 alignment to measured HOME_COUNTS
            diff = ((HOME_COUNTS[m_id] - pos + 2048) % 4096) - 2048
            self.home_counts[m_id] = pos + diff
            self.last_deg[m_id] = (pos - self.home_counts[m_id]) / (COUNTS_PER_DEG * GEAR_RATIO[m_id])

            # Write PID + Velocity Feedforward
            self.check(*self.pkt.write2ByteTxRx(self.port, m_id, POS_D_GAIN, D_GAIN))
            self.check(*self.pkt.write2ByteTxRx(self.port, m_id, POS_I_GAIN, I_GAIN))
            self.check(*self.pkt.write2ByteTxRx(self.port, m_id, POS_P_GAIN, P_GAIN))
            self.check(*self.pkt.write2ByteTxRx(self.port, m_id, FF_GAIN, FF1_GAIN))

            # Initial profile before holding current position
            self.set_profile_one(m_id, 1000, ACCEL_MS)
            self.check(*self.pkt.write4ByteTxRx(self.port, m_id, GOAL, pos & 0xFFFFFFFF))
            print(f"Motor {m_id} ready at {pos} counts (home = {self.home_counts[m_id]})")

        self._last_profile = (1000, min(ACCEL_MS, 500))
        self.set_torque(True)

    def write4_retry(self, m_id, addr, val):
        for _ in range(3):
            res, err = self.pkt.write4ByteTxRx(self.port, m_id, addr, val)
            if res == COMM_SUCCESS and err == 0:
                return
            self.port.clearPort()
            time.sleep(0.02)
        self.check(res, err)

    def set_profile_one(self, m_id, move_ms, accel_ms):
        accel_ms = min(accel_ms, move_ms // 2)
        self.write4_retry(m_id, ACCELERATION, 0)
        self.write4_retry(m_id, VELOCITY, move_ms)
        self.write4_retry(m_id, ACCELERATION, accel_ms)

    def set_profile(self, move_ms, accel_ms):
        accel_ms = min(accel_ms, move_ms // 2)
        if self._last_profile == (move_ms, accel_ms):
            return
        for m_id in self.ids:
            self.set_profile_one(m_id, move_ms, accel_ms)
        self._last_profile = (move_ms, accel_ms)

    # reads current counts (signed so negative mode 4 counts work)
    def read_counts(self, m_id):
        pos, res, err = self.pkt.read4ByteTxRx(self.port, m_id, PRESENT_POSITION)
        self.check(res, err)
        if pos >= 2**31:
            pos -= 2**32
        return pos

    # turns torque on or off for all motors (with retry on bus glitch)
    def set_torque(self, enable):
        val = 1 if enable else 0
        for m_id in self.ids:
            for attempt in range(3):
                res, err = self.pkt.write1ByteTxRx(self.port, m_id, TORQUE, val)
                if res == COMM_SUCCESS and err == 0:
                    break
                self.port.clearPort()
                time.sleep(0.02)
            else:
                self.check(res, err)
        self.torque_on = enable

    # sends a clamped degree offset (from home) to one motor (with retry on bus glitch)
    def move_deg(self, m_id, deg):
        deg = max(-MAX_DEG, min(MAX_DEG, deg))
        target = int(round(self.home_counts[m_id] + deg * COUNTS_PER_DEG * GEAR_RATIO[m_id]))
        self.write4_retry(m_id, GOAL, target & 0xFFFFFFFF)
        self.last_deg[m_id] = deg
        return deg

    # sends synchronized goal positions to all motors at target joint speed (deg/s)
    def move_all_deg(self, deg_by_id, speed_deg_s=SPEED_DEG_S):
        clamped = {m_id: max(-MAX_DEG, min(MAX_DEG, deg)) for m_id, deg in deg_by_id.items()}
        max_delta = max(abs(clamped[m_id] - self.last_deg.get(m_id, 0.0)) for m_id in clamped)
        if max_delta < 0.05:
            duration = 0.0
        else:
            duration = max(0.2, max_delta / max(0.1, speed_deg_s))
            move_ms = int(round(duration * 1000))
            self.set_profile(move_ms, min(ACCEL_MS, move_ms // 2))

        self.sync_goal.clearParam()
        for m_id, deg in clamped.items():
            target = int(round(self.home_counts[m_id] + deg * COUNTS_PER_DEG * GEAR_RATIO[m_id]))
            param = list(target.to_bytes(4, byteorder="little", signed=True))
            if not self.sync_goal.addParam(m_id, param):
                raise RuntimeError(f"GroupSyncWrite addParam failed for ID {m_id}")
        res = self.sync_goal.txPacket()
        if res != COMM_SUCCESS:
            raise RuntimeError(self.pkt.getTxRxResult(res))

        for m_id, deg in clamped.items():
            self.last_deg[m_id] = deg
        return duration

    # turns torque off, restores Velocity-Based Profile, and closes USB port
    def close(self):
        if self.torque_on:
            try:
                self.set_torque(False)
                for m_id in self.ids:
                    self.pkt.write1ByteTxRx(self.port, m_id, DRIVE_MODE, self.orig_drive.get(m_id, 0))
                print("Torque off (Velocity-Based Profile restored).")
            except Exception:
                print("Warning: couldnt turn torque off.")
        self.port.closePort()


# gets linkage half-angle (rad) from top-link height d (m) above RCM
def get_half_angle(d):
    d = max(D_MIN, min(D_MAX, d))
    val = max(-1.0, min(1.0, d / (4.0 * L_CRANK)))
    return math.acos(val)


def yaw(line, deg, ins_mm=0.0, pitch_deg=0.0, speed_deg_s=SPEED_DEG_S):
    d = max(D_MIN, min(D_MAX, D_HOME - ins_mm / 1000.0))
    dh_deg = math.degrees(get_half_angle(d) - get_half_angle(D_HOME))
    targets = {
        MOTORS["Yaw"]: SIGN["Yaw"] * deg,
        MOTORS["Pitch_1"]: SIGN["Pitch_1"] * (pitch_deg - dh_deg),
        MOTORS["Pitch_2"]: SIGN["Pitch_2"] * (pitch_deg + dh_deg),
    }
    return line.move_all_deg(targets, speed_deg_s)


# continuous smooth yaw sweep using Time-Based Profile + GroupSyncWrite
def sweep_yaw(line, end_deg, ins_mm, pitch_deg=0.0, speed_deg_s=SPEED_DEG_S):
    duration = yaw(line, end_deg, ins_mm, pitch_deg, speed_deg_s)
    time.sleep(duration + 0.5)


def main():
    line = MotorLine(MOTORS.values())
    try:
        line.connect()
        input("Press Enter to move to home and start Path Accuracy (Yaw) (Ctrl+C anytime to stop)...")
        print("Moving to home (0 deg, 0 mm)...")
        dur = yaw(line, 0.0, 0.0, 0.0)
        time.sleep(dur + HOLD)

        if INSERTION != 0.0 or PITCH_OFFSET != 0.0:
            print(f"Moving to {INSERTION} mm insertion, {PITCH_OFFSET:+.1f} deg pitch...")
            dur = yaw(line, 0.0, INSERTION, PITCH_OFFSET)
            time.sleep(dur + HOLD)

        print(f"Moving to start yaw angle ({START_ANGLE:+.1f} deg)...")
        dur = yaw(line, START_ANGLE, INSERTION, PITCH_OFFSET)
        time.sleep(dur + HOLD)

        for r in range(1, TRIALS + 1):
            print(f"\n--- Trial {r} of {TRIALS} ---")

            # Sweep 1: START -> END (CW)
            print(f"Sweeping {START_ANGLE:+.1f} -> {END_ANGLE:+.1f} deg at {SPEED_DEG_S} deg/s...")
            sweep_yaw(line, END_ANGLE, INSERTION, PITCH_OFFSET, SPEED_DEG_S)
            time.sleep(HOLD)

            # Sweep 2: END -> START (CCW)
            print(f"Sweeping {END_ANGLE:+.1f} -> {START_ANGLE:+.1f} deg at {SPEED_DEG_S} deg/s...")
            sweep_yaw(line, START_ANGLE, INSERTION, PITCH_OFFSET, SPEED_DEG_S)
            time.sleep(HOLD)

        print("Returning to 0 deg yaw...")
        dur = yaw(line, 0.0, INSERTION, PITCH_OFFSET)
        time.sleep(dur + HOLD)

        print("Returning to Home (max upwards, 0 deg)...")
        dur = yaw(line, 0.0, 0.0, 0.0)
        time.sleep(dur + HOLD)
        print("Path accuracy (yaw) completed — holding at Home. Press Ctrl+C to turn torque off and exit.")
        while True:
            time.sleep(0.5)

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        line.close()


if __name__ == "__main__":
    main()
