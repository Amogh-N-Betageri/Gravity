"""Interactive CLI manual joint jogger & teach-mode calibrator (FR11, FR12, FR17, FR18)."""

from __future__ import annotations

import argparse

from gravity_arm_controller import GravityArmController
from kinematics import forward_kinematics


HELP_TEXT = """
Commands:
  j <idx 1..4> <deg>     Set joint idx to absolute angle (deg), e.g. 'j 1 45'
  step <idx 1..4> <ddeg> Increment joint idx by ddeg, e.g. 'step 2 -1'
  xyz <x> <y> <z> [p]    Move via IK to (x, y, z) mm [optional pitch deg], e.g. 'xyz 92 -92 15'
  mag on | off           Toggle KK-P40/25 electromagnet relay
  home                   Return smoothly to Home pose
  save home|pick|place   Save current pose to calibration.json (FR12)
  status                 Print current joint angles, TCP XYZ, INA219 currents & LJ12A3 state
  quit                   Exit safely (magnet OFF)
"""


def run_cli(simulate: bool = True) -> None:
    ctrl = GravityArmController(simulate=simulate)
    print(f"GRAVITY Manual Control & Teach CLI ({ctrl.backend.mode_name} mode)")
    print(HELP_TEXT)
    try:
        while True:
            raw = input("gravity> ").strip()
            if not raw:
                continue
            parts = raw.split()
            cmd = parts[0].lower()

            try:
                if cmd in ("quit", "exit", "q"):
                    break
                elif cmd == "help":
                    print(HELP_TEXT)
                elif cmd == "j" and len(parts) == 3:
                    idx = int(parts[1]) - 1
                    val = float(parts[2])
                    q = list(ctrl.cmd_joints_deg)
                    q[idx] = val
                    out = ctrl.move_joints_direct(q, smooth=True, duration_s=0.6)
                    print("Joints (deg):", [round(a, 2) for a in out])
                elif cmd == "step" and len(parts) == 3:
                    idx = int(parts[1]) - 1
                    delta = float(parts[2])
                    q = list(ctrl.cmd_joints_deg)
                    q[idx] += delta
                    out = ctrl.move_joints_direct(q, smooth=False)
                    print("Joints (deg):", [round(a, 2) for a in out])
                elif cmd == "xyz" and len(parts) in (4, 5):
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    pitch = float(parts[4]) if len(parts) == 5 else None
                    out = ctrl.move_cartesian(x, y, z, pitch_deg=pitch, duration_s=1.0)
                    print("IK Joints (deg):", [round(a, 2) for a in out])
                elif cmd == "mag" and len(parts) == 2:
                    ctrl.set_magnet(parts[1].lower() in ("on", "1", "true"))
                elif cmd == "home":
                    ctrl.move_home()
                elif cmd == "save" and len(parts) == 2:
                    res = ctrl.teach_save_station(parts[1].lower())
                    print("Saved:", res)
                elif cmd == "status":
                    snap = ctrl.get_snapshot()
                    tcp = forward_kinematics(snap["act_joints_deg"], ctrl.cfg.geometry)[:4]
                    print(
                        f"State={snap['state']} | Cmd={snap['cmd_joints_deg']} | Act={snap['act_joints_deg']}\n"
                        f"TCP={[round(v, 1) for v in tcp]} (mm, deg) | ServoI={snap['servo_currents_a']} A\n"
                        f"Magnet={'ON' if snap['magnet_on'] else 'OFF'} ({snap['magnet_current_a']} A) | "
                        f"PickSensor={snap['pick_sensor_detected']} | Residual={snap['residual_mm']} mm"
                    )
                else:
                    print("Unknown command. Type 'help'.")
            except Exception as exc:
                print(f"Error: {exc}")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        ctrl.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="GRAVITY Manual Control & Teach CLI")
    p.add_argument("--hw", action="store_true", help="Connect to real Raspberry Pi 5 hardware")
    args = p.parse_args()
    run_cli(simulate=not args.hw)
