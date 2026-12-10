"""Rendering cost cuts must not change what navigation sees or how the robot moves.

* navigation camera: depth + segmentation from one draw, bit-identical to two draws;
  the colour image is skipped while the panel's camera view is closed;
* simplified display meshes (controllers/mesh_lod.py): only on display geoms, thin
  shells keep both sides, shape error inside one cell.
"""
import unittest

import mujoco
import numpy as np

from controllers.mesh_lod import LOD_DIRNAME, simplify
from controllers.mujoco_runtime import MujocoRuntime
from controllers.mujoco_scene import SCENE_XML, SCENE_XML_RUBBER, load_scene_model


class NavigationCameraTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = MujocoRuntime(agent_bridge=False)
        for _ in range(15):               # the camera opens in the loop's thread after step 0
            cls.rt.step_once()
        cls.camera = cls.rt.patrol.detector.camera

    @classmethod
    def tearDownClass(cls):
        cls.rt.close()

    def two_draws(self):
        """The former capture: one draw for depth, one for segmentation."""
        r = self.camera.renderer
        r.update_scene(self.rt.data, camera=self.camera.camera, scene_option=self.camera.scene_option)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        r.enable_depth_rendering(); depth = r.render().copy(); r.disable_depth_rendering()
        r.enable_segmentation_rendering(); seg = r.render().copy(); r.disable_segmentation_rendering()
        return depth, seg

    def test_one_draw_gives_the_same_depth_and_segmentation(self):
        self.assertIsNotNone(self.camera)
        depth_ref, seg_ref = self.two_draws()
        for want_rgb in (True, False):
            rgb, depth, seg, _ = self.camera.capture(rgb=want_rgb)
            self.assertEqual(rgb is not None, want_rgb)
            self.assertEqual(depth.dtype, depth_ref.dtype)
            self.assertTrue(np.array_equal(depth, depth_ref), "depth differs from a separate depth draw")
            self.assertTrue(np.array_equal(seg, seg_ref), "segmentation differs from a separate draw")
        self.assertGreater(float(depth.max()), 0.5)          # the office is in view, not an empty image

    def scan_and_publish(self):
        """A scan, then the view: not on the scan's own step, on the next one."""
        det = self.rt.patrol.detector
        det.update(self.rt.steps * self.rt.control_dt)
        det.publish_view()                     # the scan's own step: nothing drawn yet
        self.assertIsNotNone(det._view_wait)
        det.publish_view()                     # next step
        self.assertIsNone(det._view_wait)

    def test_colour_image_only_while_camera_view_open(self):
        rt = self.rt
        rt.camera_view_open = False
        rt.latest_head_rgb = None
        self.scan_and_publish()
        self.assertIsNone(rt.get_head_frame()[0])
        rt.camera_view_open = True
        self.scan_and_publish()
        frame, _ = rt.get_head_frame()
        self.assertEqual(frame.shape, (self.camera.height, self.camera.width, 3))
        rt.camera_view_open = False


class DisplayMeshLodTest(unittest.TestCase):
    def test_simplified_meshes_are_display_only(self):
        for scene in (SCENE_XML, SCENE_XML_RUBBER):
            m = load_scene_model(scene)
            text = scene.read_text(encoding="utf-8")
            self.assertIn(f'file="{LOD_DIRNAME}/', text)
            lod = {i for i in range(m.nmesh) if f'"{m.mesh(i).name}" file="{LOD_DIRNAME}/' in text}
            self.assertTrue(lod)
            for g in range(m.ngeom):
                if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_dataid[g] in lod:
                    self.assertEqual((m.geom_contype[g], m.geom_conaffinity[g], m.geom_group[g]), (0, 0, 2))
            self.assertLess(m.nmeshface, 300_000)

    def test_thin_shell_keeps_both_sides(self):
        # A 2 mm thick plate, finely tessellated, simplified with 5 mm cells.
        n = 40
        xs, ys = np.meshgrid(np.linspace(0, 0.1, n), np.linspace(0, 0.1, n))
        grid = np.column_stack([xs.ravel(), ys.ravel()])
        top = np.column_stack([grid, np.full(len(grid), 0.002)])
        bottom = np.column_stack([grid, np.zeros(len(grid))])
        verts = np.vstack([top, bottom])
        quads = [(i * n + j, i * n + j + 1, (i + 1) * n + j + 1, (i + 1) * n + j) for i in range(n - 1) for j in range(n - 1)]
        faces = []
        for a, b, c, d in quads:
            faces += [(a, b, c), (a, c, d)]                                       # top faces +z
            faces += [(a + n * n, c + n * n, b + n * n), (a + n * n, d + n * n, c + n * n)]   # bottom faces -z
        verts2, faces2, normals = simplify(verts, np.asarray(faces), 0.005)
        self.assertLess(len(faces2), len(faces) / 3)                         # 2.5 mm grid, 5 mm cells
        tri = verts2[faces2]
        face_normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        up = face_normal[:, 2] > 0
        self.assertTrue(up.any() and (~up).any(), "one side of the plate vanished")
        self.assertTrue(np.all(tri[up][..., 2] > 0.0015), "top side pulled into the bottom side")
        self.assertTrue(np.all(tri[~up][..., 2] < 0.0005), "bottom side pulled into the top side")
        self.assertTrue(np.all(np.sign(normals[..., 2]) == np.where(up, 1, -1)[:, None]))


if __name__ == "__main__":
    unittest.main()
