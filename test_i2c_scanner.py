"""Standalone I2C1 bus scanner (0x40 PCA9685; direct INA219 at 0x41/0x44/0x45/0x48/0x49)."""

from __future__ import annotations

import argparse
import json

from config import load_config
from hardware_interface import create_backend


def main() -> None:
    parser = argparse.ArgumentParser(description="Scan direct I2C1 bus devices")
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
