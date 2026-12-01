"""Subsystem test: toggle KK-P40/25 electromagnet relay and verify INA219 current draw."""

from __future__ import annotations

import argparse
import time

from gravity_arm_controller import GravityArmController


def main() -> None:
    parser = argparse.ArgumentParser(description="Test KK-P40/25 electromagnet relay & INA219")
    parser.add_argument("--hw", action="store_true", help="Run on physical Raspberry Pi 5")
    parser.add_argument("--toggles", type=int, default=3, help="Number of ON/OFF pulses")
    args = parser.parse_args()

    ctrl = GravityArmController(simulate=not args.hw)
    try:
        for k in range(1, args.toggles + 1):
            ctrl.set_magnet(True)
            time.sleep(0.45)
            on_snap = ctrl.get_snapshot()
            print(
                f"Pulse {k} ON : magnet_current={on_snap['magnet_current_a']:.3f} A "
                f"@ {on_snap['magnet_bus_voltage_v']:.2f} V"
            )
            ctrl.set_magnet(False)
            time.sleep(0.35)
            off_snap = ctrl.get_snapshot()
            print(f"Pulse {k} OFF: magnet_current={off_snap['magnet_current_a']:.3f} A")
    finally:
        ctrl.shutdown()


if __name__ == "__main__":
    main()
