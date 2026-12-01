"""Exercise semantic destinations against the configured office map."""
import json
import math
import unittest
from pathlib import Path
from unittest.mock import MagicMock

from navigation.global_planner import NoValidPath
from navigation.lane_map import LaneMap
from navigation.occupancy_grid import OccupancyGrid
from navigation.route_graph import DirectedRouteGraph
from navigation.route_manager import RouteManager
from navigation.semantic_locations import Locations
from navigation.multi_route_controller import MultiRouteController

ROOT = Path(__file__).resolve().parents[1]
def config(name):
    return json.loads((ROOT/'configs'/name).read_text(encoding='utf8'))


class SemanticNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manager = RouteManager(config('factory_v2.json'))
        cls.graph = DirectedRouteGraph(cls.manager)
        cls.grid = OccupancyGrid(LaneMap(config('navigation_map_v2.json')))
        cls.catalog = Locations(ROOT/'configs/semantic_locations.json', cls.graph.nodes)

    def test_names(self):
        for n in range(1,6):
            for name in [str(n),f'Phong_Hop_{n}',f'PHÒNG HỌP {n}',f'phong hop {n}',f'Meeting Room {n}',f'phòng {n}']:
                self.assertEqual(self.catalog.resolve(name)['target_node'],f'DOOR_{n}')
        with self.assertRaises(ValueError): self.catalog.resolve('office Z')

    def test_bad_catalog(self):
        rows=config('semantic_locations.json')
        file=MagicMock()
        for bad in [dict(rows[1],aliases=['Meeting Room 1']),dict(rows[1],target_node='EXIT')]:
            file.read_text.return_value=json.dumps([rows[0],bad])
            with self.assertRaises(ValueError): Locations(file,self.graph.nodes)

    def test_room_paths(self):
        for target in ['DOOR_1','DOOR_2','DOOR_3','DOOR_4','DOOR_5','LOBBY']:
            plan=self.graph.plan_path_to_target(self.graph.nodes['ENTRY'],target,self.grid)
            self.assertEqual(plan['waypoints'][-1],target)
            self.assertGreater(plan['length_m'],0)

    def test_between_nodes(self):
        plan=self.graph.plan_path_to_target((14.52,16),'DOOR_1',self.grid)
        self.assertEqual(plan['waypoints'],['RIGHT_LANE','NORTH','DOOR_1'])
        self.assertEqual(plan['path'][0],(14.52,16))

    def test_invalid_localization(self):
        for pos in [(math.nan,0),(0,0)]:
            with self.assertRaises(ValueError): self.graph.plan_path_to_target(pos,'DOOR_3',self.grid)

    def test_door_to_door_uses_return_leg(self):
        plan=self.graph.plan_path_to_target(self.graph.nodes['DOOR_1'],'DOOR_3',self.grid)
        self.assertEqual(plan['waypoints'],['DOOR_1','NORTH','DOOR_3'])
        self.assertEqual([r[0] for r in plan['refs']],['return_1','room_3'])

    def test_elevator_names(self):
        for name in ['Thang_May','thang máy','THANG MAY','Elevator','lift','Về thang máy','cửa thang máy']:
            self.assertEqual(self.catalog.resolve(name)['target_node'],'ENTRY')

    def test_every_door_plans_back_to_elevator(self):
        for n in range(1,6):
            for start in [self.graph.nodes[f'DOOR_{n}'],(self.graph.nodes[f'DOOR_{n}'][0]+.08,self.graph.nodes[f'DOOR_{n}'][1]-.05)]:
                plan=self.graph.plan_path_to_target(tuple(start),'ENTRY',self.grid)
                self.assertEqual(plan['waypoints'],[f'DOOR_{n}','NORTH','RIGHT_LANE','LOBBY','ENTRY'])
                self.assertEqual(plan['refs'][0][0],f'return_{n}')
                self.assertTrue(all(e['grid'].segment_free(a,b) for e in plan['edges'] for a,b in zip(e['path'],e['path'][1:])))
        mid=self.graph.plan_path_to_target((14.52,16),'ENTRY',self.grid)
        self.assertEqual(mid['waypoints'],['NORTH','RIGHT_LANE','LOBBY','ENTRY'])

    def test_arrival(self):
        plan=self.graph.plan_path_to_target(self.graph.nodes['DOOR_1'],'DOOR_1',self.grid)
        self.assertFalse(plan['edges'])
        ctrl=MagicMock(restoring=False,destination='Phong_Hop_1')
        MultiRouteController._semantic_arrival(ctrl,{})
        ctrl.selector.stop.assert_called_once()
        self.assertEqual(ctrl.scheduler.transition.call_args.args[0],'ARRIVED')

    def test_fault_and_obstacle_handover(self):
        for state in ['FAULT','WAITING_FOR_CLEAR_PATH','REPLANNING','PAUSED']:
            ctrl=MagicMock()
            ctrl.scheduler.state=state
            with self.assertRaises(ValueError): MultiRouteController._activate_target(ctrl,'LOBBY','Lobby')
            ctrl.selector.select.assert_not_called()

    def test_unavailable(self):
        ctrl=MagicMock(route_manager=self.manager)
        ctrl.availability_provider.return_value=False
        with self.assertRaises(ValueError): MultiRouteController.navigate_to_location(ctrl,'Lobby')
        ctrl._activate_target.assert_not_called()

    def controller(self):
        from collections import deque
        from navigation.local_planner import LocalPlanner
        from navigation.route_scheduler import RouteScheduler
        from navigation.command_adapter import CommandSelector
        from navigation.safety_supervisor import SafetySupervisor
        c=MultiRouteController.__new__(MultiRouteController)
        c.runtime=MagicMock()
        c.runtime.fault=None
        c.runtime.keys.stop_generation=c.last_stop_generation=0
        c.runtime.timeline.is_playing.return_value=True
        c.state=dict(base_position_m=[*self.graph.nodes['ENTRY'],.8],base_orientation_wxyz=[1,0,0,0],
                     base_linear_velocity_world_m_s=[0,0,0],base_angular_velocity_world_rad_s=[0,0,0])
        c.runtime.policy.feedback.read_feedback.return_value=c.state
        c.route_manager=self.manager
        c.grid=self.grid
        c.config=config('navigation.json')
        c.braking=config('navigation_braking.json')
        c.runtime.loco_cfg={'checkpoint_sha256':c.braking['checkpoint_sha256']}
        c.safety=SafetySupervisor(c.config['safety'],c.braking)
        c.local=LocalPlanner(c.config['local'])
        c.selector=CommandSelector(c.runtime.keys,[-1]*3,[1]*3)
        c.scheduler=RouteScheduler(config('patrol_route_settings.json')['schedule'])
        c.detector=MagicMock(timestamp=0,obstacles=[])
        c.now=c.sim_time=0
        c.destination=c.active_route=c.saved_patrol=c.blocked_since=None
        c.refresh_obstacles=MagicMock()
        c.velocity_history=deque(maxlen=30)
        c.record=lambda state,cmd: cmd
        return c

    def test_follow_room_and_hold(self):
        c=self.controller()
        c.navigate_to_location('Meeting Room 1')
        for j in range(90):
            self.assertIsNotNone(c.edge)
            c.state['base_position_m'][:2]=c.edge['goal']
            nodes=c.route_plan['waypoints']
            index=c.segment_index+1
            if index+1<len(nodes):
                a,b=(self.graph.nodes[n] for n in nodes[index:index+2])
                yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            else: yaw=1.5708
            c.state['base_orientation_wxyz']=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
            c.now+=.1
            cmd=c.command(.1)
            if c.scheduler.state=='ARRIVED': break
        self.assertEqual(c.scheduler.state,'ARRIVED')
        self.assertEqual(c.command(.1),[0.,0.,0.])

    def walk(self,c,arrival_yaw,limit=120):
        """Teleport along each verified leg, as test_follow_room_and_hold does."""
        for j in range(limit):
            self.assertIsNotNone(c.edge)
            c.state['base_position_m'][:2]=c.edge['goal']
            nodes=c.route_plan['waypoints']
            index=c.segment_index+1
            if index+1<len(nodes):
                a,b=(self.graph.nodes[n] for n in nodes[index:index+2])
                yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            else: yaw=arrival_yaw
            c.state['base_orientation_wxyz']=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
            c.now+=.1
            c.command(.1)
            if c.scheduler.state=='ARRIVED': return

    def test_return_to_elevator_from_every_door(self):
        for n in range(1,6):
            c=self.controller()
            c.state['base_position_m'][:2]=self.graph.nodes[f'DOOR_{n}']
            c.runtime.last_state=c.state
            c.return_to_elevator()
            self.assertEqual(c.destination,'Thang_May')
            self.assertEqual(c.route_plan['waypoints'],[f'DOOR_{n}','NORTH','RIGHT_LANE','LOBBY','ENTRY'])
            self.walk(c,3.14159)
            self.assertEqual(c.scheduler.state,'ARRIVED')
            self.assertLess(math.dist(c.state['base_position_m'][:2],self.graph.nodes['ENTRY']),.01)

    def test_return_when_already_at_elevator(self):
        c=self.controller()
        c.runtime.last_state=c.state
        c.return_to_elevator()
        self.assertEqual(c.scheduler.state,'STOPPED')
        self.assertIsNone(c.destination)

    def test_patrol_can_start_after_returning(self):
        c=self.controller()
        c.state['base_position_m'][:2]=self.graph.nodes['DOOR_4']
        c.runtime.last_state=c.state
        c.return_to_elevator()
        self.walk(c,3.14159)
        self.assertEqual(c.scheduler.state,'ARRIVED')
        c.route_mode=c.alternate_first='room_1'
        c.select_route('room_2')
        c.start()
        self.assertEqual(c.scheduler.state,'WAITING_START')
        self.assertIsNone(c.destination)

    def test_handover_and_resume(self):
        c=self.controller()
        c.active_route='room_1'
        c.segment_index=1
        c.cycle_start=0
        c.state['base_position_m'][:2]=self.graph.nodes['LOBBY']
        c.selector.select('AUTO PATROL')
        c.scheduler.transition('MOVING_SEGMENT',0)
        c.navigate_to_location('Lobby')
        self.assertEqual(c.command(.1),[0.,0.,0.])
        self.assertEqual(c.saved_patrol,('room_1',1))
        self.assertEqual(c.scheduler.state,'ARRIVED')
        c.resume_patrol()
        c.state['base_position_m'][:2]=self.graph.nodes['RIGHT_LANE']
        c.finish_edge(c.state)
        self.assertEqual((c.active_route,c.segment_index),('room_1',2))

    def test_obstacle_then_emergency(self):
        c=self.controller()
        c.navigate_to_location('Meeting Room 1')
        c.detector.obstacles=[dict(kind='human',bounds=[[17.5,8.2],[17.6,8.3]])]
        self.assertEqual(c.command(.1),[0.,0.,0.])
        self.assertEqual(c.scheduler.state,'WAITING_FOR_CLEAR_PATH')
        c.state['base_position_m'][2]=.1
        self.assertEqual(c.command(.1),[0.,0.,0.])
        self.assertEqual(c.scheduler.state,'FAULT')
        with self.assertRaises(ValueError): c.navigate_to_location('Lobby')
