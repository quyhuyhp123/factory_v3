"""Test people placed on the robot's path (simulation-only obstacle tool)."""
import math
import random
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from navigation import blocker_humans as bh

try:
    import pxr  # noqa: F401  (present in Isaac Sim's Python)
    HAS_PXR = True
except ImportError:
    HAS_PXR = False

LINE = [(0., 0.), (10., 0.)]
L_SHAPE = [(0., 0.), (0., 4.), (6., 4.)]


class PlacementTests(unittest.TestCase):
    def test_project_and_point_at(self):
        self.assertAlmostEqual(bh.project(L_SHAPE, (1., 6.)), 4.+1.)
        (x, y), heading = bh.point_at(L_SHAPE, 5.)
        self.assertEqual((round(x, 6), round(y, 6)), (1., 4.))
        self.assertAlmostEqual(heading, 0.)

    def test_always_ahead_of_robot_and_facing_it(self):
        for seed in range(200):
            x, y, yaw = bh.pick_pose(LINE, (1., 0.), random.Random(seed))
            self.assertGreaterEqual(x, 1.+2.5-1e-9)
            self.assertLessEqual(x, 10.-.6+1e-9)
            self.assertAlmostEqual(abs(yaw), math.pi)  # path runs +X, person faces -X

    def test_robot_distance_spacing_and_avoid_zones(self):
        for seed in range(100):
            x, y, _ = bh.pick_pose(L_SHAPE, (0., 0.), random.Random(seed), others=[(3., 4.)],
                                   avoid=[((0., 4.), 1.2)])
            self.assertGreaterEqual(math.dist((x, y), (0., 0.)), 2.)
            self.assertGreaterEqual(math.dist((x, y), (3., 4.)), 1.5)
            self.assertGreaterEqual(math.dist((x, y), (0., 4.)), 1.2)

    def test_no_room_ahead(self):
        with self.assertRaisesRegex(ValueError, 'path ahead'):
            bh.pick_pose(LINE, (8., 0.), random.Random(1))
        with self.assertRaises(ValueError):
            bh.pick_pose([(0., 0.)], (0., 0.), random.Random(1))


def office_nav(position, state='IDLE', plan=None):
    """Minimal stand-in for MultiRouteController on the office map."""
    import json
    from navigation.route_manager import RouteManager
    cfg = json.loads((bh.ROOT/'configs/factory_v2.json').read_text())
    manager = RouteManager(cfg)
    state_dict = dict(base_position_m=[*position, .78], base_orientation_wxyz=[1, 0, 0, 0],
                      base_linear_velocity_world_m_s=[0, 0, 0], base_angular_velocity_world_rad_s=[0, 0, 0])
    return SimpleNamespace(route_manager=manager, route_plan=plan, scheduler=SimpleNamespace(state=state),
                           runtime=SimpleNamespace(last_state=state_dict), selected_route=lambda: 'room_3')


class GuidancePathTests(unittest.TestCase):
    def test_idle_at_elevator_uses_selected_patrol(self):
        nav = office_nav((16.9, 7.2))   # ENTRY (elevator)
        path, label = bh.guidance_path(nav)
        nodes = nav.route_manager.data['nodes']
        self.assertEqual(path, [tuple(nodes[n]) for n in ['ENTRY', 'LOBBY', 'RIGHT_LANE', 'NORTH', 'DOOR_3']])
        self.assertIn('room_3', label)

    def test_idle_at_door_uses_way_back(self):
        nav = office_nav((6.2, 26.18), state='ARRIVED', plan={'path': [(16.9, 7.2), (6.2, 26.18)]})
        path, label = bh.guidance_path(nav)
        self.assertEqual(path[-1], tuple(nav.route_manager.data['nodes']['ENTRY']))
        self.assertIn('elevator', label)

    def test_moving_uses_current_plan(self):
        plan = {'path': [(17.4, 8.2), (17.4, 8.83), (14.52, 8.83), (14.52, 26.18)]}
        path, label = bh.guidance_path(office_nav((14.52, 12.), state='MOVING_SEGMENT', plan=plan))
        self.assertEqual(path, plan['path'])


class BodyTests(unittest.TestCase):
    def test_uniform_layout(self):
        for style in ('male', 'female'):
            parts = {p['name']: p for p in bh.body_parts(style)}
            top = max(bh.extent(p)[1][2] for p in parts.values())
            self.assertTrue(1.65 < top < 1.80, top)
            # Badge on the left chest (+Y), facing forward, on the shirt front.
            badge = parts['Badge']
            self.assertGreater(badge['center'][1], 0)
            self.assertGreater(badge['center'][0], parts['Torso']['size'][0]/2)
            self.assertTrue(badge.get('texture'))
            # Both arms hang down symmetrically beside the body; nothing raised or held forward.
            for name in ('Sleeve', 'Arm', 'Hand'):
                left, right = parts[name+'L']['center'], parts[name+'R']['center']
                self.assertEqual((left[0], left[2]), (right[0], right[2]))
                self.assertAlmostEqual(left[1], -right[1])
            self.assertLess(parts['HandR']['center'][2], parts['Belt']['center'][2])
            self.assertTrue(all(p['center'][0] == 0 for n, p in parts.items() if n.startswith(('Arm', 'Hand', 'Sleeve'))))
            self.assertFalse({'ThumbR', 'FistR', 'ForearmR', 'UpperArmR'} & set(parts))
            colliders = [p for p in parts.values() if p.get('collide')]
            self.assertEqual({p['name'] for p in colliders}, {'LegL', 'LegR', 'Torso', 'Head'})
            lo = [min(bh.extent(p)[0][i] for p in colliders) for i in range(3)]
            hi = [max(bh.extent(p)[1][i] for p in colliders) for i in range(3)]
            # Detector keeps objects in 0.06-1.9 m; footprint about a real person's.
            self.assertLess(lo[2], .1)
            self.assertLess(hi[2], 1.9)
            self.assertLess(hi[1]-lo[1], .6)
        self.assertIn('HairLong', {p['name'] for p in bh.body_parts('female')})

    def test_config(self):
        c = bh.load_config()
        self.assertTrue((bh.ROOT/c['badge_texture']).is_file())
        for key in ('shirt', 'pants', 'skin', 'badge'):
            self.assertEqual(len(c['uniform'][key]), 3)


class SpawnTests(unittest.TestCase):
    def test_spawn_alternates_styles_limits_and_clears(self):
        nav = office_nav((16.9, 7.2))
        stage = MagicMock()
        people = bh.BlockerHumans(stage, nav, rng=random.Random(3))
        with patch.object(bh, 'build_person') as build:
            infos = [people.spawn() for _ in range(3)]
            with self.assertRaisesRegex(ValueError, 'max'):
                people.spawn()
        self.assertEqual([i['style'] for i in infos], ['male', 'female', 'male'])
        self.assertTrue(all(i['robot_idle'] for i in infos))
        spots = [i['position'] for i in infos]
        for a in range(3):
            self.assertGreaterEqual(math.dist(spots[a], (16.9, 7.2)), 2.)
            for b in range(a):
                self.assertGreaterEqual(math.dist(spots[a], spots[b]), 1.5)
        self.assertEqual(build.call_args_list[0].args[1], bh.ROOT_PRIM+'/Human_01')
        self.assertEqual(people.count, 3)
        self.assertEqual(people.clear(), 3)
        stage.RemovePrim.assert_called_once_with(bh.ROOT_PRIM)
        self.assertEqual(people.count, 0)


@unittest.skipUnless(HAS_PXR, 'USD (pxr) is only available in Isaac Sim Python')
class UsdTests(unittest.TestCase):
    def test_person_is_detected_as_human_obstacle(self):
        from pxr import Usd, UsdGeom
        from navigation.obstacle_detector import SceneObstacleDetector
        from navigation.lane_map import LaneMap
        import json
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        bh.build_person(stage, bh.ROOT_PRIM+'/Human_01', 14.52, 16., math.pi/2, 'male', bh.load_config())
        bh.build_person(stage, bh.ROOT_PRIM+'/Human_02', 12., 26.18, 0., 'female', bh.load_config())
        nav_map = json.loads((bh.ROOT/'configs/navigation_map_v2.json').read_text())
        found = SceneObstacleDetector(stage, nav_map).update(1.)
        self.assertTrue(found)
        self.assertTrue(all(o['kind'] == 'human' for o in found))
        self.assertEqual({o['human_id'] for o in found}, {bh.ROOT_PRIM+'/Human_01', bh.ROOT_PRIM+'/Human_02'})
        first = [o for o in found if o['human_id'].endswith('01')]
        lo = [min(o['bounds'][0][i] for o in first) for i in (0, 1)]
        hi = [max(o['bounds'][1][i] for o in first) for i in (0, 1)]
        self.assertTrue(lo[0] < 14.52 < hi[0] and lo[1] < 16. < hi[1])
        lane = LaneMap(nav_map, found)
        self.assertFalse(lane.safe((14.52, 16.)))
        self.assertTrue(lane.safe((14.52, 12.)))
        stage.RemovePrim(bh.ROOT_PRIM)
        self.assertEqual(SceneObstacleDetector(stage, nav_map).update(2.), [])


if __name__ == '__main__':
    unittest.main()
