"""configs/semantic_zones.json must agree with the architectural floorplan.

Ground truth = the wall/glass segments of the V10 floorplan (controllers/mujoco_scene.py).
Run scripts/validate_semantic_zones.py for the full report incl. MuJoCo trips.
"""
import json
import unittest
from pathlib import Path

from controllers.mujoco_runtime import MujocoRuntime
from navigation.semantic_zone_check import run_static_checks

ROOT = Path(__file__).resolve().parents[1]


class SemanticZoneAccuracyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rt = MujocoRuntime(agent_bridge=False)
        try:
            locs = json.loads((ROOT / "configs/semantic_locations.json").read_text(encoding="utf-8-sig"))
            cls.r = run_static_checks(rt.patrol.zone_map, rt.patrol.free_space, locs)
        finally:
            rt.close()

    def bad(self, key):
        return [row for row in self.r[key] if not row["ok"]]

    def test_every_real_door_detected_and_centred(self):
        self.assertEqual(self.bad("doors"), [])
        self.assertEqual(self.r["phantom_doors"], [])
        for d in self.r["doors"]:
            if d.get("center_err_m") is not None:
                self.assertLessEqual(d["center_err_m"], 0.05, d)

    def test_zone_edges_follow_walls(self):
        self.assertEqual(self.bad("edges"), [])

    def test_zones_do_not_reach_through_walls_or_overlap(self):
        self.assertEqual(self.bad("connectivity"), [])
        self.assertEqual(self.r["layout"]["overlaps"], [])

    def test_locate_flips_exactly_at_each_door(self):
        self.assertEqual(self.bad("boundaries"), [])

    def test_every_resolved_goal_is_safe_and_in_the_right_zone(self):
        self.assertEqual(self.bad("targets"), [])


if __name__ == "__main__":
    unittest.main()
