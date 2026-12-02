"""End-to-end verification of MuJoCo Unitree G1 runtime + MultiRouteController + Agent Bridge."""
import math
import time
import unittest
import requests

from controllers.mujoco_runtime import MujocoRuntime


class MujocoRuntimeTests(unittest.TestCase):
    def test_stand_walk_navigate_and_blockers(self):
        rt = MujocoRuntime(agent_bridge=True, bridge_port=0)
        port = rt.agent_session.bridge.port
        base = f"http://127.0.0.1:{port}"
        try:
            # 1. Stand balanced for 1.5s (75 steps @ 50Hz)
            for _ in range(75):
                rt.step_once()
            st0 = requests.get(base + "/status", timeout=3).json()
            self.assertFalse(st0["emergency_stop"], f"Fault while standing: {st0}")
            self.assertGreater(st0["position"][2], 0.65, f"Robot fell while standing: z={st0['position'][2]}")

            # 2. Send semantic navigation command via HTTP bridge (exact same API as Chat UI)
            tok = st0["motion_token"]
            r = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-1", "If-Motion-Token": tok},
                json={"command": "navigate_to", "params": {"location_id": "Phong_Hop_1"}},
                timeout=3,
            )
            self.assertEqual(r.status_code, 202)

            # 3. Turn 90 deg at ENTRY (~3.5s at 0.5 rad/s) and walk forward (~4.5s)
            for _ in range(500):
                rt.step_once()
                if rt.agent_session.pending:
                    time.sleep(0.002)
            st1 = requests.get(base + "/status", timeout=3).json()
            moved = math.dist(st0["position"][:2], st1["position"][:2])
            self.assertFalse(st1["emergency_stop"], f"Fault while walking: {st1}")
            self.assertGreater(st1["position"][2], 0.65, f"Robot fell while walking: z={st1['position'][2]}")
            self.assertGreater(moved, 0.15, f"Robot did not walk far enough: {moved:.3f}m")
            self.assertEqual(st1["location_id"], "Phong_Hop_1")

            # 4. Spawn and clear blocker human via HTTP bridge
            r2 = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-2"},
                json={"command": "spawn_blocker", "params": {}},
                timeout=3,
            )
            self.assertEqual(r2.status_code, 202)
            for _ in range(10):
                rt.step_once()
            st2 = requests.get(base + "/status", timeout=3).json()
            self.assertEqual(st2["blocking_people"], 1)

            r3 = requests.post(
                base + "/command",
                headers={"Idempotency-Key": "mj-e2e-3"},
                json={"command": "clear_blockers", "params": {}},
                timeout=3,
            )
            self.assertEqual(r3.status_code, 202)
            for _ in range(10):
                rt.step_once()
            st3 = requests.get(base + "/status", timeout=3).json()
            self.assertEqual(st3["blocking_people"], 0)
        finally:
            rt.close()


if __name__ == "__main__":
    unittest.main()
