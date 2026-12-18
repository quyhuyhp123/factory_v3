"""Finding the water bottle with the head camera (perception/object_locator.py), against the simulation's truth:
RL standing where the fetch task looks from (LOOK_M behind the stance), the bottle nudged along the desk; both
detectors (YOLO11n COCO on the colour image when its ONNX model is there, MuJoCo's segmentation image)."""
import json
import unittest

import numpy as np

from controllers import fetch_task as F
from perception.object_locator import ObjectLocator, combine, load_config
from perception.yolo_config import ROOT
from tests.test_bottle_grasp import BOTTLE, bottle_runtime, stand_at_desk

CAMERA = json.loads((ROOT / "configs/perception.json").read_text(encoding="utf-8"))["camera"]
YOLO = (ROOT / load_config()["yolo"]["model"]).is_file()
DESK_EDGE_TO_BOTTLE_M = 0.10
LOOK_BACK = F.LOOK_M + F.STANCE_FWD_M - DESK_EDGE_TO_BOTTLE_M   # stand_at_desk(back): as at the look pose


class LocateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = bottle_runtime()
        cls.obj = cls.rt.scene_objects[0]

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def _stand(self, back, dy=0.0):
        (bx, by), bz = BOTTLE["position_m"], BOTTLE["surface_z_m"]
        self.rt._set_object_pose(self.obj, bx, by + dy, bz)
        stand_at_desk(self.rt, back=back)
        return self.rt.grasp.object_pose(self.obj)[0]

    def _check(self, detector):
        loc = ObjectLocator(self.rt.model, self.rt.data, CAMERA, dict(load_config(), detector=detector))
        try:
            for dy in (-0.10, 0.08):
                truth = self._stand(LOOK_BACK, dy)
                frames = []
                for _ in range(3):
                    est = loc.locate(self.obj, expect=BOTTLE["position_m"])
                    self.assertIsNotNone(est, (detector, dy))
                    frames.append(est)
                    for _ in range(10):
                        self.rt.step_once()
                base = combine(frames)["base"]
                self.assertLess(float(np.linalg.norm(base[:2] - truth[:2])), 0.01, (detector, dy, base, truth))
                self.assertAlmostEqual(float(base[2]), float(truth[2]), delta=0.01)
            self._stand(0.30)                    # at the pick stance it is below the camera's view
            self.assertIsNone(loc.locate(self.obj, expect=BOTTLE["position_m"]))
        finally:
            loc.close()

    def test_segmentation_finds_it_within_a_centimetre(self):
        self._check("segmentation")

    @unittest.skipUnless(YOLO, "YOLO11n COCO model not exported (checkpoints/yolo/yolo11n_640.onnx)")
    def test_yolo_finds_it_within_a_centimetre(self):
        self._check("yolo")

    def test_it_is_not_taken_for_something_far_from_where_it_is_believed(self):
        loc = ObjectLocator(self.rt.model, self.rt.data, CAMERA, dict(load_config(), detector="segmentation"))
        try:
            self._stand(LOOK_BACK)
            far = np.asarray(BOTTLE["position_m"]) + [0.0, 1.0]
            self.assertIsNone(loc.locate(self.obj, expect=far))
        finally:
            loc.close()


if __name__ == "__main__":
    unittest.main()
