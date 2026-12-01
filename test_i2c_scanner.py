"""Standalone I2C bus & TCA9548A multiplexer scanner (0x40 PCA9685, 0x70/0x71 mux, INA219)."""

from __future__ import annotations

import argparse
import json

from config import load_config
from hardware_interface import create_backend


def main() -> None:
    parser = argparse.ArgumentParser(description="Scan I2C bus and TCA9548A channels")
    parser.add_argument("--hw", action="store_true", help="Probe physical /dev/i2c-1 on Raspberry Pi 5")
    args = parser.parse_args()

    cfg = load_config()
    backend = create_backend(cfg, simulate=not args.hw)
    try:
        results = backend.scan_i2c()
        print(json.dumps(results, indent=2))
    finally:
        backend.close()


if __name__ == "__main__":
    main()
