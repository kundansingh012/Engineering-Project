"""
Mecanum forward/inverse kinematics, following the formulas taught in
MTRN4068/8068 Lab 8 (see Code/basic functions/Sample Code for odometry
calculations/). This is a verification/comparison track for pose estimation -
the IMU-fused heading computed on the Arduino remains the primary method used
for actual robot control. See thesis_odometry_plan.md (Claude memory) for why.

Geometry constants are THIS rover's own, measured directly on the chassis
(2026-09-23) - not the reference lab's robot, which has different dimensions.
"""

import math

# Wheel radius, meters (matches WHEEL_DIAMETER_M=0.075 in the firmware)
R = 0.0375

# Half the left-right wheel spacing (measured center-to-center: 190mm)
LX = 0.095

# Half the front-back wheel spacing (measured center-to-center: 157.5mm)
LY = 0.07875


def forward_kinematics(w_fl, w_fr, w_bl, w_br):
    """Wheel angular velocities (rad/s) -> robot-frame (vx, vy, wz) in m/s, m/s, rad/s."""
    vx = (R / 4.0) * (w_fl + w_fr + w_bl + w_br)
    vy = (R / 4.0) * (-w_fl + w_fr + w_bl - w_br)
    wz = (R / (4.0 * (LX + LY))) * (-w_fl + w_fr - w_bl + w_br)
    return vx, vy, wz


def inverse_kinematics(vx, vy, wz):
    """Robot-frame (vx, vy, wz) -> wheel angular velocities (rad/s)."""
    w_fl = (1.0 / R) * (vx - vy - (LX + LY) * wz)
    w_fr = (1.0 / R) * (vx + vy + (LX + LY) * wz)
    w_bl = (1.0 / R) * (vx + vy - (LX + LY) * wz)
    w_br = (1.0 / R) * (vx - vy + (LX + LY) * wz)
    return w_fl, w_fr, w_bl, w_br


def rpm_to_rad_s(rpm):
    return rpm * 2.0 * math.pi / 60.0


if __name__ == "__main__":
    # Dry-run validation, matching the reference lab's Task A1 approach: hand-computed
    # expected outputs for pure forward, pure strafe, and pure rotation wheel patterns.
    tests = [
        ("pure forward (all wheels +10 rad/s)", (10, 10, 10, 10)),
        ("pure strafe left (-,+,+,- pattern)", (-10, 10, 10, -10)),
        ("pure rotation CW (+,-,+,- pattern)", (10, -10, 10, -10)),
    ]
    print(f"R={R} m, LX={LX} m, LY={LY} m, LX+LY={LX+LY} m\n")
    for name, (w_fl, w_fr, w_bl, w_br) in tests:
        vx, vy, wz = forward_kinematics(w_fl, w_fr, w_bl, w_br)
        print(f"{name}:")
        print(f"  wheels(rad/s) FL={w_fl} FR={w_fr} BL={w_bl} BR={w_br}")
        print(f"  -> vx={vx:.4f} m/s  vy={vy:.4f} m/s  wz={wz:.4f} rad/s ({math.degrees(wz):.2f} deg/s)")

        # Round-trip check: inverse_kinematics(forward_kinematics(w)) should recover w
        back = inverse_kinematics(vx, vy, wz)
        print(f"  round-trip wheels: {[round(x, 4) for x in back]}")
        print()
