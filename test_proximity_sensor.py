"""Subsystem test: poll LJ12A3-4-Z/BX inductive proximity sensor via PC817 isolator."""

from __future__ import annotations

import argparse
import time

from config import load_config
from hardware_interface import create_backend


def main() -> None:
    parser = argparse.ArgumentParser(description="Monitor LJ12A3 inductive proximity sensor")
    parser.add_argument("--hw", action="store_true", help="Read physical GPIO on Raspberry Pi 5")
    parser.add_argument("--seconds", type=float, default=5.0, help="Polling duration (seconds)")
    args = parser.parse_args()

    cfg = load_config()
    backend = create_backend(cfg, simulate=not args.hw)
    print(f"Polling LJ12A3 (GPIO BCM {cfg.electronics.pick_sensor_pin}) for {args.seconds:.1f} s...")
    t_end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < t_end:
            tel = backend.read_telemetry()
            print(
                f"\rPick={ 'METAL' if tel.pick_sensor_detected else 'CLEAR' } | "
                f"Place={ 'METAL' if tel.place_sensor_detected else 'CLEAR' } | "
                f"EStop={ 'TRIPPED' if tel.hardware_estop_tripped else 'OK' }",
                end="",
                flush=True,
            )
            time.sleep(0.1)
        print()
    finally:
        backend.close()


if __name__ == "__main__":
    main()
