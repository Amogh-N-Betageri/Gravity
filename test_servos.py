"""Subsystem test: step each SER0066 servo gently and check INA219 current."""

from __future__ import annotations

import argparse
import time

from gravity_arm_controller import GravityArmController


def main() -> None:
    parser = argparse.ArgumentParser(description="Test all 4 SER0066 servo channels")
    parser.add_argument("--hw", action="store_true", help="Run on physical Raspberry Pi 5")
    parser.add_argument("--delta", type=float, default=10.0, help="Test excursion in degrees (default 10)")
    args = parser.parse_args()

    ctrl = GravityArmController(simulate=not args.hw)
    try:
        base_q = list(ctrl.cmd_joints_deg)
        for i, jc in enumerate(ctrl.cfg.joints):
            target = list(base_q)
            step = args.delta if target[i] + args.delta <= jc.max_deg else -args.delta
            target[i] += step
            print(f"Testing {jc.label} (PCA ch {jc.pca_channel}): {base_q[i]:.1f} -> {target[i]:.1f} deg")
            ctrl.move_joints_direct(target, smooth=True, duration_s=0.6)
            time.sleep(0.15)
            snap = ctrl.get_snapshot()
            print(f"  Current={snap['servo_currents_a'][i]:.3f} A, Act={snap['act_joints_deg'][i]:.2f} deg")
            ctrl.move_joints_direct(base_q, smooth=True, duration_s=0.6)
        print("Servo subsystem test complete.")
    finally:
        ctrl.shutdown()


if __name__ == "__main__":
    main()
