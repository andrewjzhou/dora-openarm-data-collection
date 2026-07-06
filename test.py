#!/usr/bin/env python3
"""Move a single OpenArm motor to a target position (radians).

Usage (venv deactivated — needs system python3 with openarm_can):

    python3 test.py <canport> <motor_id 1-8> <target_rad>

    e.g.  python3 test.py can0 5 0.5

All motors are enabled and hold their current position (so the arm
does not sag); only the selected motor is smoothly interpolated to the
target. Everything is disabled on exit or Ctrl+C.
"""

import argparse
import time

import numpy as np
import openarm_can as oa

ARM_MOTOR_TYPES = [
    oa.MotorType.DM8009, oa.MotorType.DM8009,   # J1, J2
    oa.MotorType.DM4340, oa.MotorType.DM4340,   # J3, J4
    oa.MotorType.DM4310, oa.MotorType.DM4310, oa.MotorType.DM4310,  # J5-J7
]
ARM_SEND_IDS = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07]
ARM_RECV_IDS = [0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17]

# Hold gains per arm joint (light PD, same spirit as the calibration script)
HOLD_KPS = [40.0, 40.0, 30.0, 30.0, 15.0, 15.0, 10.0]
HOLD_KDS = [1.5, 1.5, 1.2, 1.2, 0.8, 0.8, 0.8]
GRIPPER_KP, GRIPPER_KD = 10.0, 0.9

MOVE_SPEED = 0.5  # rad/s for the interpolated move


def main():
    parser = argparse.ArgumentParser(
        description="Move one OpenArm motor to a target position [rad]")
    parser.add_argument("canport", help="CAN interface, e.g. can0")
    parser.add_argument("motor_id", type=int, choices=range(1, 9),
                        help="motor ID 1-7 = arm joints, 8 = gripper")
    parser.add_argument("target", type=float, help="target position [rad]")
    args = parser.parse_args()

    openarm = oa.OpenArm(args.canport, True)
    openarm.init_arm_motors(ARM_MOTOR_TYPES, ARM_SEND_IDS, ARM_RECV_IDS)
    openarm.init_gripper_motor(oa.MotorType.DM4310, 0x08, 0x18)
    openarm.set_callback_mode_all(oa.CallbackMode.STATE)

    print("Enabling all motors (hold current pose)...")
    openarm.enable_all()
    time.sleep(0.1)
    openarm.recv_all()

    arm = openarm.get_arm()
    grip = openarm.get_gripper()

    try:
        # Hold every joint where it currently is.
        arm_q = [m.get_position() for m in arm.get_motors()]
        grip_q = grip.get_motors()[0].get_position()
        arm.mit_control_all([
            oa.MITParam(kp, kd, q, 0.0, 0.0)
            for kp, kd, q in zip(HOLD_KPS, HOLD_KDS, arm_q)
        ])
        grip.mit_control_all([oa.MITParam(GRIPPER_KP, GRIPPER_KD, grip_q, 0.0, 0.0)])
        openarm.recv_all()

        # Select the target motor.
        if args.motor_id == 8:
            comp, idx, kp, kd = grip, 0, GRIPPER_KP, GRIPPER_KD
        else:
            idx = args.motor_id - 1
            comp, kp, kd = arm, HOLD_KPS[idx], HOLD_KDS[idx]

        q0 = comp.get_motors()[idx].get_position()
        q1 = args.target
        print(f"Motor {args.motor_id}: {q0:+.4f} rad ({np.rad2deg(q0):+.1f} deg)"
              f"  ->  {q1:+.4f} rad ({np.rad2deg(q1):+.1f} deg)")

        # Smooth linear interpolation to the target.
        duration = max(1.0, abs(q1 - q0) / MOVE_SPEED)
        n_steps = int(duration / 0.005)
        for i in range(n_steps + 1):
            alpha = i / n_steps
            q = q0 + (q1 - q0) * alpha
            comp.mit_control_one(idx, oa.MITParam(kp, kd, q, 0.0, 0.0))
            openarm.recv_all()
            time.sleep(0.005)

        # Report where it actually ended up.
        time.sleep(0.3)
        openarm.recv_all()
        m = comp.get_motors()[idx]
        print(f"Reached: {m.get_position():+.4f} rad "
              f"({np.rad2deg(m.get_position()):+.1f} deg), "
              f"torque {m.get_torque():+.2f} Nm")
        print("Holding for 2 s ...")
        end = time.time() + 2.0
        while time.time() < end:
            openarm.recv_all()
            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n[INFO] Ctrl+C -> stopping safely")
    finally:
        openarm.disable_all()
        print("[INFO] Motors disabled, exiting.")


if __name__ == "__main__":
    main()
