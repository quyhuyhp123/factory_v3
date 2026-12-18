"""Run Unitree G1 Office V2 simulation in MuJoCo with Control Panel, Perception & Agent Bridge."""
import argparse
import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controllers.inspire_hand import HAND_OPTIONS
from controllers.mujoco_runtime import MujocoRuntime


def main():
    parser = argparse.ArgumentParser(description="Unitree G1 MuJoCo Office V2 Simulator")
    parser.add_argument("--headless", action="store_true", help="Run without opening 3D viewer or Control Panel")
    parser.add_argument("--no-panel", action="store_true", help="Disable companion Tkinter Control Panel")
    parser.add_argument("--no-perception", action="store_true", help="Disable Head Camera + YOLO perception")
    parser.add_argument("--port", type=int, default=8765, help="Agent Bridge HTTP port (default: 8765)")
    parser.add_argument("--host", default="127.0.0.1", help="Agent Bridge bind host (default: 127.0.0.1)")
    parser.add_argument("--no-bridge", action="store_true", help="Disable HTTP Agent Bridge")
    parser.add_argument("--rebuild-scene", action="store_true", help="Force regenerate office_g1.xml")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (0 = run until closed)")
    parser.add_argument("--hands", choices=sorted(HAND_OPTIONS), default=None,
                        help="Robot hands for this run: inspire (Inspire RH56DFTP) or rubber (original). "
                             "Default: the saved choice in configs/robot_hands.json (set from the control panel)")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
    print("=" * 68)
    print("  Unitree G1 — MuJoCo Office V2 Simulator")
    if not args.no_bridge:
        print(f"  Agent Bridge HTTP : http://{args.host}:{args.port}")
    print("  Controls          : W/A/S/D or Arrow keys | Space=Lock/Unlock Cam | P=Pause | X=Stop | R=Reset")
    print("=" * 68)

    hands = args.hands
    carried = None          # operator speed / controller kept across a hands restart
    while True:
        runtime = MujocoRuntime(
            agent_bridge=not args.no_bridge,
            bridge_host=args.host,
            bridge_port=args.port,
            rebuild_scene=args.rebuild_scene,
            enable_perception=(not args.no_perception) and (not args.headless),
            hands=hands,
        )
        print(f"  Robot hands       : {HAND_OPTIONS[runtime.hands]}")
        print(f"  Water bottle      : {'on' if runtime.scene_objects else 'off (control panel: Chai nước)'}")
        if carried is not None:
            runtime.restore_operator_settings(carried)
            print(f"  Kept settings     : {runtime.status_message}")
        runtime.run(headless=args.headless, duration_s=args.duration, with_panel=not args.no_panel)
        if not runtime.restart_requested:
            break
        # Hands or water bottle changed from the control panel: start again with the saved
        # choices, keeping the operator's speed and controller.
        carried = runtime.operator_settings()
        hands = None
        print("  Restarting with the new robot hands / water bottle setting ...")


if __name__ == "__main__":
    main()
