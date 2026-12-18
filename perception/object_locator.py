"""Where an object to pick up stands, from the head camera (RGB-D): the water bottle for the fetch task.

  detection   "yolo": YOLO11n COCO (configs/object_locator.json) on the colour image, the object's class
              (bottle); "segmentation": MuJoCo's segmentation image instead (ideal detector, same view)
  depth       the depth pixels in the middle columns of the box (the bottle's axis line of sight), the nearest
              cluster only (desk / wall behind it left out), back-projected to world points
  estimate    top: their highest point; axis: their mean pushed back along the view ray by the bottle's radius
              (the camera sees the front of the cylinder); base: top - the object's height, on the desk top
The object's size (radius, height) is its profile (configs/manipulation.json); its position is measured.
Nothing here commands the robot: the fetch task asks locate() on a few frames while standing still and takes
the median (combine()).
"""
import json
import math
import threading

import numpy as np

from perception.yolo_config import ROOT, load_config as load_yolo_config

CONFIG = ROOT / "configs/object_locator.json"


def load_config():
    return json.loads(CONFIG.read_text(encoding="utf-8"))


class ObjectLocator:
    def __init__(self, model, data, camera_config, config=None):
        self.model, self.data = model, data
        self.config = dict(config or load_config())
        self.camera_config = dict(camera_config, detector="segmentation")   # depth (+ segmentation) images
        self._camera = None
        self._camera_thread = None
        self._yolo = None
        self.last = None              # the last locate(): dict (see locate) or None

    @property
    def detector(self):
        return self.config.get("detector", "yolo")

    def close(self):
        if self._camera is not None and self._camera_thread == threading.get_ident():
            self._camera.close()
        self._camera = None

    def _cam(self):
        """The camera, opened in the thread that draws with it (an OpenGL context belongs to one thread)."""
        if self._camera is None or self._camera_thread != threading.get_ident():
            from perception.sim_sensors import SimRgbdCamera
            self._camera = SimRgbdCamera(self.model, self.data, self.camera_config)
            self._camera_thread = threading.get_ident()
        return self._camera

    def _detector(self):
        if self._yolo is None:
            from perception.yolo_detector import YoloOnnx
            self._yolo = YoloOnnx(load_yolo_config(self.config["yolo"]))
        return self._yolo

    # ------------------------------------------------------------------ detection
    def _boxes(self, obj, cam):
        """(boxes [(x0, y0, x1, y1, confidence)], depth, pose) of obj's kind in one frame."""
        kind = self.config["classes"].get(obj["kind"], obj["kind"])
        if self.detector == "segmentation":
            _, depth, seg, pose = cam.capture(rgb=False)
            found = [o for o in cam.detect_objects(depth, seg, pose) if o["label"] == kind]
            boxes = [tuple(o["bbox_xyxy"]) + (1.0,) for o in found]
            return boxes, depth, pose
        rgb, depth, _, pose = cam.capture(rgb=True)
        dets, _ = self._detector().detect(rgb)
        boxes = [tuple(int(round(v)) for v in d["bbox_xyxy"]) + (d["confidence"],) for d in dets
                 if d["class_name"] == kind and d["confidence"] >= self.config["min_confidence"]]
        return boxes, depth, pose

    def _estimate(self, obj, box, depth, pose, cam):
        """Base position of obj from the depth pixels in its box, or None (too few)."""
        x0, y0, x1, y1, conf = box
        cfg, r, h = self.config, float(obj["radius_m"]), float(obj["height_m"])
        cx, half = (x0 + x1) / 2.0, max(1.0, (x1 - x0) * cfg["axis_columns_fraction"] / 2.0)
        u0, u1 = int(math.floor(cx - half)), int(math.ceil(cx + half)) + 1
        patch = depth[max(0, y0):y1 + 1, max(0, u0):u1].astype(np.float64)
        vs, us = np.mgrid[max(0, y0):y1 + 1, max(0, u0):u1]
        lo, hi = cfg["depth_range_m"]
        ok = (patch > lo) & (patch < hi)
        if ok.sum() < cfg["min_points"]:
            return None
        near = np.percentile(patch[ok], 5)
        ok &= patch < near + 2.0 * r + cfg["depth_margin_m"]           # the bottle, not the desk / wall behind
        dd, us, vs = patch[ok], us[ok], vs[ok]
        p, R = pose
        local = np.stack([(us - cam.width / 2) / cam.f * dd, -(vs - cam.height / 2) / cam.f * dd, -dd], axis=-1)
        world = p + local @ R.T
        top = float(np.percentile(world[:, 2], 98))
        body = world[world[:, 2] < top - cfg["neck_m"]]                 # the cylinder, below the narrower neck
        if len(body) < cfg["min_points"]:
            return None
        front = body[:, :2].mean(axis=0)
        ray = front - p[:2]
        ray = ray / max(1e-9, float(np.linalg.norm(ray)))
        axis = front + r * ray
        return {"base": np.array([axis[0], axis[1], top - h]), "top_z": top, "confidence": float(conf),
                "bbox_xyxy": [int(x0), int(y0), int(x1), int(y1)], "points": int(len(world)),
                "distance_m": float(np.linalg.norm(axis - p[:2]))}

    # ------------------------------------------------------------------ the answer
    def locate(self, obj, expect=None):
        """Where obj stands now, seen in one head camera frame: dict with "base" (world x, y, z of its bottom,
        on the desk top), "top_z", "confidence", "bbox_xyxy", "points", "distance_m", or None (not seen).
        expect: (x, y) it is believed near: the nearest detection to it, none further than max_offset_m."""
        cam = self._cam()
        boxes, depth, pose = self._boxes(obj, cam)
        est = [e for e in (self._estimate(obj, b, depth, pose, cam) for b in boxes) if e is not None]
        est = [e for e in est if e["distance_m"] <= self.config["max_range_m"]]
        if expect is not None:
            ex = np.asarray(expect, float)[:2]
            est = [e for e in est if np.linalg.norm(e["base"][:2] - ex) <= self.config["max_offset_m"]]
            est.sort(key=lambda e: float(np.linalg.norm(e["base"][:2] - ex)))
        else:
            est.sort(key=lambda e: -e["confidence"])
        self.last = est[0] if est else None
        return self.last


def combine(estimates):
    """One estimate from several frames' locate(): the median base and top, the best frame's other fields."""
    best = dict(max(estimates, key=lambda e: e["confidence"]))
    best["base"] = np.median(np.array([e["base"] for e in estimates]), axis=0)
    best["top_z"] = float(np.median([e["top_z"] for e in estimates]))
    best["frames"] = len(estimates)
    return best
