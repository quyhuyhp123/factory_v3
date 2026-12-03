"""Perception fusion, free-trip planning and behaviour decisions (no simulator)."""
import json
import math
import unittest
from pathlib import Path

import numpy as np

from navigation.free_space import FreeSpace
from navigation.free_trip import plan_free_trip,inflate
from navigation.lane_map import LaneMap
from navigation.occupancy_grid import OccupancyGrid
from navigation.safety_supervisor import obstacle_in_path,near_path
from perception.obstacle_tracker import ObstacleTracker

ROOT=Path(__file__).resolve().parents[1]


def wall(x0,y0,x1,y1): return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]


def room(h=4.):
    """10 x h m room with outer walls, plus the map config of the office."""
    walls=[wall(-.1,-.1,10.1,0),wall(-.1,h,10.1,h+.1),wall(-.1,-.1,0,h+.1),wall(10,-.1,10.1,h+.1)]
    fs=FreeSpace.from_boxes(walls,[(-1,-1),(11,h+1)])
    cfg=json.loads((ROOT/'configs/navigation_map_v2.json').read_text())
    cfg=dict(cfg,allowed_lanes=[{'polygon':[[0,0],[.1,0],[.1,.1],[0,.1]]}])  # tiny lane: free space does the work
    return fs,cfg


def tracker_cfg():
    return json.loads((ROOT/'configs/perception.json').read_text(encoding='utf8'))['tracker']


class TrackerTests(unittest.TestCase):
    def test_lidar_cluster_labelled_by_camera_and_static_walls_ignored(self):
        fs,_=room(); t=ObstacleTracker(tracker_cfg(),fs)
        rng=np.random.default_rng(1)
        person=np.c_[5+rng.uniform(-.15,.15,40),2+rng.uniform(-.05,.05,40),rng.uniform(.3,1.6,40)]
        walls=np.c_[rng.uniform(0,10,200),np.full(200,4.02),rng.uniform(.3,1.6,200)]
        floor=np.c_[rng.uniform(0,10,50),rng.uniform(0,4,50),np.zeros(50)]
        rows=t.update(0.,np.vstack([person,walls,floor]),[{'label':'person','world_xy':[5.05,2.1],'depth_m':3.}],(2.,2.))
        self.assertEqual(len(rows),1)
        self.assertEqual((rows[0]['kind'],rows[0]['label']),('human','person'))
        c=[(rows[0]['bounds'][0][i]+rows[0]['bounds'][1][i])/2 for i in (0,1)]
        self.assertLess(math.dist(c,(5,2)),.1)
        self.assertGreaterEqual(rows[0]['bounds'][1][0]-rows[0]['bounds'][0][0],.5)  # person footprint enforced
        # Camera looks away: the lidar-only cluster keeps its label.
        rows=t.update(.2,person,[],(2.,2.))
        self.assertEqual(rows[0]['label'],'person')
        # Gone for longer than the memory: dropped.
        self.assertEqual(t.update(2.,np.zeros((0,3)),[],(2.,2.)),[])

    def test_unseen_cluster_is_unknown_object(self):
        fs,_=room(); t=ObstacleTracker(tracker_cfg(),fs)
        box=np.c_[np.linspace(7,7.5,20),np.full(20,1.),np.full(20,.3)]
        rows=t.update(0.,box,[],(2.,2.))
        self.assertEqual((rows[0]['kind'],rows[0]['label']),('object','unknown'))


class FreeTripTests(unittest.TestCase):
    def setUp(self):
        self.fs,self.cfg=room()
    def grid(self,obstacles=()):
        return OccupancyGrid(LaneMap(self.cfg,list(obstacles),[[-2,-2],[24,32]],self.fs))
    def test_plan_anywhere_to_anywhere(self):
        g=self.grid(); plan=plan_free_trip(g,(1.,1.),(9.,3.),1.57,'GOAL')
        self.assertTrue(plan['free']); self.assertEqual(plan['waypoints'][-1],'GOAL')
        self.assertAlmostEqual(plan['length_m'],math.dist((1,1),(9,3)),delta=.3)
        self.assertTrue(all(g.map.safe(p) for p in plan['path']))
    def test_person_gets_wide_berth_and_blocking_object_falls_back(self):
        self.fs,self.cfg=room(6.)   # 6 m wide: room to pass a person with social clearance
        person={'id':'p','kind':'human','bounds':[[4.75,2.75],[5.25,3.25]]}
        g=self.grid([person]); fixed=self.grid()
        extra={'human':.75,'object':.2}
        plan=plan_free_trip(g,(1.,3.),(9.,3.),None,'G',extra,fixed)
        gap=min(math.hypot(max(4.75-x,0,x-5.25),max(2.75-y,0,y-3.25)) for a,b in zip(plan['path'],plan['path'][1:])
                for x,y in [(a[0]+(b[0]-a[0])*k/20,a[1]+(b[1]-a[1])*k/20) for k in range(21)])
        self.assertGreater(gap,g.map.radius+.7)                      # passes with social clearance
        self.assertFalse(plan['through_obstacles'])
        wall_box={'id':'b','kind':'object','bounds':[[4.8,0.],[5.2,6.]]}  # blocks the whole room
        plan=plan_free_trip(self.grid([wall_box]),(1.,3.),(9.,3.),None,'G',extra,fixed)
        self.assertTrue(plan['through_obstacles'])                   # walk up to it, then ask for help
        found=obstacle_in_path((1.,3.),plan['path'],[wall_box],g.map.radius+.05,6.)
        self.assertEqual(found[0]['id'],'b'); self.assertAlmostEqual(found[1],3.8,delta=.15)
    def test_tight_start_gets_escape_leg(self):
        g=self.grid(); plan=plan_free_trip(g,(.38,2.),(9.,2.),None,'G')   # 0.38 m from the wall: body clear, 0.38 m footprint (scan margin) not
        self.assertEqual(plan['waypoints'][:2],['START','CLEAR']); self.assertTrue(plan['edges'][0]['relaxed'])
        with self.assertRaises(ValueError): plan_free_trip(g,(.3,2.),(9.,2.),None,'G')
    def test_near_path_finds_people_beside_the_route(self):
        person={'id':'p','kind':'human','bounds':[[4.,2.9],[4.5,3.4]]}
        self.assertIsNone(obstacle_in_path((1.,2.),[(1.,2.),(9.,2.)],[person],.72,6.))
        self.assertEqual(near_path((1.,2.),[(1.,2.),(9.,2.)],[person],.72+.75+.35,6.)[0][0]['id'],'p')
    def test_inflate_grows_only_perceived_obstacles(self):
        lm=LaneMap(self.cfg,[{'id':'p','kind':'human','bounds':[[1,1],[2,2]]}],None,self.fs)
        self.assertEqual(inflate(lm,{'human':.5}).obstacles[0]['bounds'],[[.5,.5],[2.5,2.5]])


class MessageTests(unittest.TestCase):
    def test_vietnamese_notices(self):
        from agent.event_watcher import MESSAGES,label_vi
        self.assertIn('thùng hàng',MESSAGES['OBJECT_BLOCKING'].format(label=label_vi('box')))
        self.assertIn('đứng yên',MESSAGES['HUMAN_PASSING'])
        self.assertIn('nhường đường',MESSAGES['HUMAN_BLOCKING'])


if __name__=='__main__': unittest.main()


class LocalAvoidanceTests(unittest.TestCase):
    def setUp(self):
        from navigation.local_avoidance import LocalAvoidance
        cfg=json.loads((ROOT/'configs/perception.json').read_text(encoding='utf8'))['local_avoidance']
        self.av=LocalAvoidance(cfg); self.stop=lambda s:.08+.65*s
    def wall_clear(self,y_wall):
        return lambda p,t: abs(p[1]-y_wall)-.67
    def test_nominal_kept_when_clear(self):
        cmd,mode,_=self.av.choose((0.,0.,0.),[.2,0.,0.],(5.,0.),lambda p,t:5.,self.stop)
        self.assertEqual((mode,cmd),('NOMINAL',[.2,0.,0.]))
    def test_sidestep_around_object_ahead(self):
        # Box 0.7 m ahead slightly left: going straight is unsafe, a right offset is not.
        clear=lambda p,t: math.hypot(max(.9-p[0],0,p[0]-1.3),max(-.05-p[1],0,p[1]-.6))-.67
        cmd,mode,_=self.av.choose((0.,0.,0.),[.2,0.,0.],(5.,0.),clear,self.stop)
        self.assertEqual(mode,'AVOID'); self.assertLess(cmd[1],0.)
    def test_yield_to_person_crossing(self):
        # Person 1.5 m ahead walking across at 0.8 m/s: every forward option meets them.
        def clear(p,t):
            px=1.5; py=-2.+.8*t
            return math.hypot(p[0]-px,p[1]-py)-.24-.67-.3
        cmd,mode,_=self.av.choose((0.,0.,0.),[.2,0.,0.],(5.,0.),clear,self.stop)
        self.assertIn(mode,('YIELD','AVOID'))
        if mode=='YIELD': self.assertEqual(cmd[:2],[0.,0.])
    def test_evade_head_on_walker(self):
        # Person walking straight at the robot: standing still is unsafe, sidestep is better.
        def clear(p,t):
            px=2.-.6*t
            return math.hypot(p[0]-px,p[1])-.24-.67-.3
        cmd=self.av.evade((0.,0.,0.),clear,self.stop)
        self.assertIsNotNone(cmd); self.assertGreater(abs(cmd[1])+abs(min(cmd[0],0.)),0.)


class TrackerVelocityTests(unittest.TestCase):
    def test_walking_person_dynamic_and_jitter_is_not(self):
        fs,_=room(6.); t=ObstacleTracker(tracker_cfg(),fs)
        rng=np.random.default_rng(3)
        def blob(x,y): return np.c_[x+rng.uniform(-.15,.15,30),y+rng.uniform(-.1,.1,30),np.full(30,1.)]
        rows=[]
        for k in range(8):   # 0.2 s steps, 0.8 m/s along +x
            rows=t.update(k*.2,blob(2+.16*k,3.),[{'label':'person','world_xy':[2+.16*k,3.],'depth_m':2.}],(1.,1.))
        self.assertTrue(rows[0]['dynamic']); self.assertAlmostEqual(rows[0]['velocity'][0],.8,delta=.2)
        t2=ObstacleTracker(tracker_cfg(),fs)
        for k in range(8):   # standing, centre jitters +-0.08 m
            rows=t2.update(k*.2,blob(5+.08*(-1)**k,3.),[],(1.,1.))
        self.assertFalse(rows[0]['dynamic'])
