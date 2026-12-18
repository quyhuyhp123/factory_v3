import unittest,json,sys,copy
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]; sys.path.append(str(ROOT/'scripts'))
from check_route_geometry import build_grid
from navigation.route_manager import RouteManager
from navigation.global_planner import NoValidPath
from navigation.route_scheduler import RouteScheduler
class MultiRouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid=build_grid(); cls.cfg=json.loads((ROOT/'configs/factory_v2.json').read_text())
    ROUTES=['room_1','room_2','room_3','room_4','room_5']
    def test_all_five_routes_valid(self):
        m=RouteManager(self.cfg)
        self.assertEqual(list(m.data['routes']),self.ROUTES)
        for n,rid in enumerate(self.ROUTES,1):
            p=m.validate(self.grid,rid)
            self.assertEqual(p['waypoints'][:4],m.data['common_nodes'])
            self.assertEqual(p['waypoints'][-1],f'DOOR_{n}')
            self.assertGreater(p['length_m'],20)
            self.assertTrue(all(e['grid'].segment_free(a,b) for e in p['edges'] for a,b in zip(e['path'],e['path'][1:])))
    def test_blocked_door_segment_only_invalidates_that_room(self):
        g=copy.copy(self.grid); g.blocked=self.grid.blocked.copy()
        for y in range(g.height):
            for x in range(g.width):
                px,py=g.cell_to_world((x,y))
                if 15.4<px<16 and abs(py-26.18)<.6: g.blocked[y,x]=True
        m=RouteManager(self.cfg)
        with self.assertRaisesRegex(NoValidPath,'INVALID_ROUTE_SEGMENT NORTH__DOOR_1'): m.validate(g,'room_1')
        for rid in self.ROUTES[1:]: self.assertEqual(m.validate(g,rid)['route_id'],rid)
    def test_identity_and_checkpoint_order(self):
        m=RouteManager(self.cfg); d=copy.deepcopy(m.data); d['source_factory_sha256']='invalid'
        with self.assertRaises(ValueError): RouteManager(self.cfg,d)
        d=copy.deepcopy(m.data); d['routes']['room_3']['ordered_nodes'].remove('NORTH')
        with self.assertRaises(ValueError): RouteManager(self.cfg,d)
    def test_route_cannot_exceed_verified_speed_profile(self):
        from navigation.speed_profile import load_speed_profile
        m=RouteManager(self.cfg); d=copy.deepcopy(m.data)
        d['routes']['room_5']['speed_limit_m_s']=load_speed_profile()['maximum_verified_m_s']+.01
        with self.assertRaisesRegex(ValueError,'velocity/tolerance'): RouteManager(self.cfg,d)
    def test_safe_actual_pose_can_connect_from_conservative_cell(self):
        # Needs a footprint whose conservative-cell band lies inside the
        # corridor allowance: the original 0.67 m one (logged case).
        from navigation.lane_map import LaneMap
        from navigation.occupancy_grid import OccupancyGrid
        nav=json.loads((ROOT/'configs/navigation_map_v2.json').read_text(encoding='utf-8-sig'))
        nav['footprint']=dict(body_radius_m=.45,step_sway_m=.08,pose_error_m=.04,margin_m=.1)
        grid=OccupancyGrid(LaneMap(nav))
        start=(14.66,16.)
        self.assertTrue(grid.map.safe(start)); self.assertFalse(grid.point_free(start))
        m=RouteManager(self.cfg); index=m.data['routes']['room_1']['ordered_nodes'].index('RIGHT_LANE')
        edge=m.edge(grid,'room_1',index,start)
        self.assertEqual(tuple(edge['path'][0]),start)
        self.assertTrue(all(edge['grid'].segment_free(a,b) for a,b in zip(edge['path'],edge['path'][1:])))
    def test_alternate_cycles_through_all_routes(self):
        m=RouteManager(self.cfg)
        self.assertEqual([m.route_id('alternate',i) for i in range(6)],self.ROUTES+['room_1'])
        self.assertEqual([m.route_id('alternate',i,'room_4') for i in range(3)],['room_4','room_5','room_1'])
        with self.assertRaises(ValueError): m.route_id('alternate',0,'route_1_blue')
        self.assertEqual(m.route_id('room_2'),'room_2')
    def test_return_routes_valid_and_not_patrol_routes(self):
        m=RouteManager(self.cfg)
        self.assertEqual(list(m.data['return_routes']),[f'return_{n}' for n in range(1,6)])
        for n in range(1,6):
            p=m.validate(self.grid,f'return_{n}')
            self.assertEqual(p['waypoints'],[f'DOOR_{n}','NORTH','RIGHT_LANE','LOBBY','ENTRY'])
            self.assertAlmostEqual(p['length_m'],m.validate(self.grid,f'room_{n}')['length_m'],delta=.05)
        self.assertNotIn('return_1',m.data['routes'])
        with self.assertRaises(ValueError): m.route_id('return_1')
        self.assertNotIn('return_1',[m.route_id('alternate',i) for i in range(10)])
    def test_bad_return_route_rejected(self):
        m=RouteManager(self.cfg)
        for change in [lambda r:r['ordered_nodes'].remove('LOBBY'),
                       lambda r:r['ordered_nodes'].__setitem__(0,'LOBBY'),
                       lambda r:r.__setitem__('speed_limit_m_s',5)]:
            d=copy.deepcopy(m.data); change(d['return_routes']['return_2'])
            with self.assertRaises(ValueError): RouteManager(self.cfg,d)
        d=copy.deepcopy(m.data); d['return_routes']['room_1']=d['return_routes'].pop('return_1')
        with self.assertRaisesRegex(ValueError,'clashes'): RouteManager(self.cfg,d)
        d=copy.deepcopy(m.data); del d['return_routes']
        RouteManager(self.cfg,d)  # older saved configs without return routes still load
    def test_fault_zeros_command_telemetry_without_waiting_for_policy_tick(self):
        from types import SimpleNamespace
        from navigation.patrol_controller import PatrolController
        from navigation.command_adapter import CommandSelector
        scheduler=RouteScheduler(json.loads((ROOT/'configs/patrol_route_settings.json').read_text())['schedule'])
        selector=CommandSelector(None,[-.5,-.5,-1],[1,.5,1]); selector.auto([.2,0,0],.02)
        controller=SimpleNamespace(scheduler=scheduler,now=3.,selector=selector,path=[(0,0)],last_command=[.2,0,0])
        PatrolController.fail(controller,'Injected runtime fault')
        self.assertEqual(controller.last_command,[0,0,0]); self.assertEqual(scheduler.state,'FAULT')
        self.assertFalse(controller.path); self.assertEqual(scheduler.completed,0)
    def test_vector_acceleration_does_not_turn_safe_command_toward_wall(self):
        import math
        from navigation.command_adapter import CommandSelector
        s=CommandSelector(None,[-.5,-.5,-1],[1,.5,1]); target=[.22,.015,.1]
        command=s.auto(target,.02,preserve_linear_direction=True)
        self.assertAlmostEqual(command[0]*target[1]-command[1]*target[0],0)
        self.assertLessEqual(math.hypot(*command[:2]),.4*.02+1e-10)
        self.assertGreater(math.cos(1.494)*command[0]-math.sin(1.494)*command[1],0)
    def test_fast_follower_command_is_scaled_into_policy_box_not_raised(self):
        from navigation.command_adapter import CommandSelector
        s=CommandSelector(None,[-.5,-.5,-1],[1,.5,1]); s.previous=[.86,-.5,-.6]
        command=s.auto([.8646,-.5024,-1.3],.02,preserve_linear_direction=True)   # 1.0 m/s, ~30 deg heading error
        self.assertGreaterEqual(command[1],-.5); self.assertGreaterEqual(command[2],-1.)
        self.assertAlmostEqual(command[0]/command[1],.8646/-.5024,places=2)   # same direction
    def test_schedule_pause_and_repeat_no_false_completion(self):
        c=json.loads((ROOT/'configs/patrol_route_settings.json').read_text())['schedule']; c.update(repeat_enabled=True,max_cycles=2)
        s=RouteScheduler(c); s.start(0); s.update(5); s.transition('TURNING',6); s.pause(7); s.resume(8)
        self.assertEqual(s.completed,0); s.transition('MOVING_TO_EXIT',99); s.route_finished(100); s.update(219.9); self.assertEqual(s.state,'CYCLE_COMPLETE')
        s.update(220); self.assertEqual(s.state,'VALIDATING_ROUTE'); s.transition('MOVING_TO_EXIT',299); s.route_finished(300)
        self.assertEqual(s.completed,2); self.assertEqual(s.state,'STOPPED')
        with self.assertRaises(ValueError): s.route_finished(301)
        s.transition('FAULT',302)
        with self.assertRaises(ValueError): s.route_finished(303)
        self.assertEqual(s.completed,2)
