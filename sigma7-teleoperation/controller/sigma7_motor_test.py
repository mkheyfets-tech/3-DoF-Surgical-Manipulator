import math
import time
import tkinter as tk

from sigma7_hardware import (
    DEFAULT_INS_GAIN, DEFAULT_PITCH_GAIN, DEFAULT_YAW_GAIN, HOME, HOME_ACCEL,
    HOME_VEL, LOOP_MS, MAX, MIN, MOTORS, TELEOP_ACCEL, TELEOP_VEL,
    SmoothFilter, compute_wall_force, connected_devices, get_hand_deltas,
    get_motor_angles,
)


def run_panel(line, sigma):
    pitch, yaw, d = line.commanded_pose()
    f_pitch = SmoothFilter(min_cutoff=1.5, beta=0.08, d_cutoff=1.0)
    f_yaw = SmoothFilter(min_cutoff=1.5, beta=0.08, d_cutoff=1.0)
    f_dz = SmoothFilter(min_cutoff=1.5, beta=4.0, d_cutoff=1.0)
    filter_on = True
    last_tick_t = time.monotonic()

    clutched = False
    homing = False
    release_job = None
    hand_ref = None
    pitch_ref, yaw_ref, d_ref = pitch, yaw, d

    root = tk.Tk()
    root.title("Sigma7 Motor Control")
    root.geometry("520x355")
    root.resizable(False, False)

    idle_msg = "HOLDING - hold SPACE to move"
    status = tk.StringVar(value=idle_msg)
    info = tk.StringVar(
        value=f"Pitch: {math.degrees(pitch):+5.1f} deg | Yaw: {math.degrees(yaw):+5.1f} deg | Ins: {(HOME - d) * 1000.0:4.1f} mm"
    )
    pitch_gain_var = tk.DoubleVar(value=DEFAULT_PITCH_GAIN)
    yaw_gain_var = tk.DoubleVar(value=DEFAULT_YAW_GAIN)
    ins_gain_var = tk.DoubleVar(value=DEFAULT_INS_GAIN)

    tk.Label(root, textvariable=status, font=("Helvetica", 11, "bold")).pack(pady=(12, 4))
    tk.Label(root, textvariable=info, font=("Courier", 11)).pack(pady=4)

    def reset_filters():
        f_pitch.reset()
        f_yaw.reset()
        f_dz.reset()

    def on_gain_change(_=None):
        nonlocal hand_ref, pitch_ref, yaw_ref, d_ref
        if clutched:
            hand_ref = sigma.get_pos()
            pitch_ref, yaw_ref, d_ref = pitch, yaw, d
            reset_filters()

    def reset_gains():
        pitch_gain_var.set(DEFAULT_PITCH_GAIN)
        yaw_gain_var.set(DEFAULT_YAW_GAIN)
        ins_gain_var.set(DEFAULT_INS_GAIN)
        on_gain_change()

    # Gain sliders
    gains_frame = tk.LabelFrame(root, text="Hand Motion Gains", padx=10, pady=6)
    gains_frame.pack(fill="x", padx=14, pady=(6, 4))

    gain_specs = [
        ("Pitch (deg/mm)", pitch_gain_var, 0.05, 1.00, 0.05),
        ("Yaw (deg/mm)", yaw_gain_var, 0.05, 1.00, 0.05),
        ("Insertion (mm/mm)", ins_gain_var, 0.25, 2.50, 0.05),
    ]
    for row_idx, (label_text, var, lo, hi, step) in enumerate(gain_specs):
        tk.Label(gains_frame, text=label_text, width=17, anchor="w").grid(row=row_idx, column=0, sticky="w")
        tk.Scale(
            gains_frame,
            variable=var,
            from_=lo,
            to=hi,
            resolution=step,
            orient="horizontal",
            length=290,
            showvalue=True,
            takefocus=False,
            command=on_gain_change,
        ).grid(row=row_idx, column=1, padx=(4, 0))

    # Clutch and button handlers
    def engage(_=None):
        nonlocal clutched, homing, release_job, hand_ref, pitch_ref, yaw_ref, d_ref, pitch, yaw, d
        if release_job is not None:
            root.after_cancel(release_job)
            release_job = None
        if clutched or not line.torque_on:
            return
        if homing:
            pitch, yaw, d = line.hold()
            line.set_profile(TELEOP_VEL, TELEOP_ACCEL)
            homing = False
        pitch_ref, yaw_ref, d_ref = pitch, yaw, d
        hand_ref = sigma.get_pos()
        reset_filters()
        clutched = True

    def do_release():
        nonlocal clutched, release_job, hand_ref, pitch, yaw, d
        release_job = None
        sigma.set_force(0.0, 0.0, 0.0)
        if not clutched:
            return
        clutched = False
        hand_ref = None
        reset_filters()
        if line.torque_on:
            pitch, yaw, d = line.hold()

    def release(_=None):
        nonlocal release_job
        if release_job is not None:
            root.after_cancel(release_job)
        release_job = root.after(40, do_release)

    def go_home():
        nonlocal pitch, yaw, d, homing
        do_release()
        if not line.torque_on:
            return
        pitch, yaw, d = 0.0, 0.0, HOME
        line.set_profile(HOME_VEL, HOME_ACCEL)
        line.move_all_deg({MOTORS["Yaw"]: 0.0, MOTORS["Pitch_1"]: 0.0, MOTORS["Pitch_2"]: 0.0}, force=True)
        homing = True
        info.set("Pitch: +0.0 deg | Yaw: +0.0 deg | Ins: 0.0 mm")
        status.set("HOMING - hold SPACE once settled")

    def toggle_torque():
        nonlocal pitch, yaw, d, homing
        do_release()
        homing = False
        if line.torque_on:
            line.set_torque(False)
            torque_btn.config(text="Torque: OFF")
            status.set("TORQUE OFF")
        else:
            pitch, yaw, d = line.hold()
            line.set_torque(True)
            torque_btn.config(text="Torque: ON")
            status.set(idle_msg)

    def toggle_filter():
        nonlocal filter_on
        filter_on = not filter_on
        reset_filters()
        filter_btn.config(text=f"Smooth: {'ON' if filter_on else 'OFF'}")

    btns = tk.Frame(root)
    btns.pack(pady=10)
    tk.Button(btns, text="Home (0 deg)", command=go_home, width=11, takefocus=False).pack(side="left", padx=4)
    torque_btn = tk.Button(btns, text="Torque: ON", command=toggle_torque, width=11, takefocus=False)
    torque_btn.pack(side="left", padx=4)
    filter_btn = tk.Button(btns, text="Smooth: ON", command=toggle_filter, width=11, takefocus=False)
    filter_btn.pack(side="left", padx=4)
    tk.Button(btns, text="Reset Gains", command=reset_gains, width=11, takefocus=False).pack(side="left", padx=4)

    root.bind("<KeyPress-space>", engage)
    root.bind("<KeyRelease-space>", release)
    root.bind("<Escape>", lambda e: do_release())

    # Main 50 Hz control loop
    def tick():
        nonlocal pitch, yaw, d, last_tick_t
        now = time.monotonic()
        dt = max(0.005, min(0.1, now - last_tick_t))
        last_tick_t = now

        try:
            pos = sigma.get_pos()

            if clutched and hand_ref is not None:
                p_gain, y_gain, i_gain = pitch_gain_var.get(), yaw_gain_var.get(), ins_gain_var.get()
                dp_raw, dy_raw, dz_raw = get_hand_deltas(pos, hand_ref, p_gain, y_gain, i_gain)

                if filter_on:
                    dp = f_pitch.filter(dp_raw, dt)
                    dy = f_yaw.filter(dy_raw, dt)
                    dz = f_dz.filter(dz_raw, dt)
                else:
                    dp, dy, dz = dp_raw, dy_raw, dz_raw

                pitch_des = pitch_ref + dp
                yaw_des = yaw_ref + dy
                d_des = d_ref + dz

                y_deg, p1_deg, p2_deg = get_motor_angles(pitch_des, yaw_des, max(MIN, min(MAX, d_des)))
                pitch, yaw, d = line.move_all_deg({
                    MOTORS["Yaw"]: y_deg,
                    MOTORS["Pitch_1"]: p1_deg,
                    MOTORS["Pitch_2"]: p2_deg,
                })
                fx, fy, fz = compute_wall_force((pitch_des, yaw_des, d_des), (pitch, yaw, d), p_gain, y_gain, i_gain)
                sigma.set_force(fx, fy, fz)
                if abs(fx) + abs(fy) + abs(fz) > 0.05:
                    status.set("LIMIT REACHED (haptic stop)")
                else:
                    status.set("MOVING")
            elif line.torque_on and not homing:
                sigma.set_force(0.0, 0.0, 0.0)
                status.set(idle_msg)

            info.set(
                f"Pitch: {math.degrees(pitch):+5.1f} deg | "
                f"Yaw: {math.degrees(yaw):+5.1f} deg | "
                f"Ins: {(HOME - d) * 1000.0:4.1f} mm"
            )
        except Exception as e:
            print(f"Control error: {e}", flush=True)
            try:
                do_release()
                status.set(f"Error: {e}")
            except Exception as stop_error:
                status.set(f"{e}. Hold failed: {stop_error}")

        root.after(LOOP_MS, tick)

    root.protocol("WM_DELETE_WINDOW", root.destroy)
    root.after(LOOP_MS, tick)
    root.mainloop()


def main():
    with connected_devices() as (line, sigma):
        run_panel(line, sigma)


if __name__ == "__main__":
    main()
