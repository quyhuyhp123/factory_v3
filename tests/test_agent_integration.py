import time
import unittest
from unittest.mock import MagicMock
from agent.runtime_session import AgentSession
try: import test_semantic_navigation as semantic  # discover -s tests
except ImportError: from tests import test_semantic_navigation as semantic  # python -m unittest tests.x

class DispatchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): semantic.SemanticNavigationTests.setUpClass()
    def setUp(self):
        n=semantic.SemanticNavigationTests().controller()
        n.speed_limit=.22
        n.runtime.last_state=n.state
        n.reason='Ready'
        n.route_mode='room_1'
        n.alternate_first='room_1'
        self.n=n
        self.session=AgentSession(n,'127.0.0.1',0)
        self.addCleanup(self.session.close)
    def send(self,kind,**params):
        return self.session.bridge.submit(dict(command=kind,params=params))['command_id']
    def pump(self):
        for i in range(200):
            self.session.before()
            self.session.publish()
            if not self.session.pending: break
            time.sleep(.005)
    def test_navigate_and_stop(self):
        cid=self.send('navigate_to',location_id='Phong_Hop_1')
        self.pump()
        self.assertEqual(self.n.destination,'Phong_Hop_1')
        self.send('stop')
        self.pump()
        self.assertEqual(self.n.scheduler.state,'STOPPED')
        events=self.session.watcher.get_events_since(0)['events']
        self.assertIn('CANCELLED',[e['metadata']['status'] for e in events if e['metadata'].get('command_id')==cid])
    def test_meeting_rooms_without_patrol(self):
        with self.assertRaises(ValueError): self.send('start_patrol',route_id='room_1')
        for i in range(1,6):
            cid=self.send('navigate_to',location_id=f'Phong_Hop_{i}')
            self.pump()
            self.assertNotIn('REJECTED',self.statuses(cid))
            self.assertEqual(self.n.destination,f'Phong_Hop_{i}')
            self.send('stop')
            self.pump()
    def statuses(self,cid):
        return [e['metadata']['status'] for e in self.session.watcher.get_events_since(0)['events'] if e['metadata'].get('command_id')==cid]
    def test_stop_key_in_manual_does_not_block_agent(self):
        # X pressed while driving by keyboard: nothing to pause, so a later
        # agent request must still be accepted.
        self.assertEqual(self.n.mode,'MANUAL')
        self.n.runtime.keys.stop_generation+=1
        self.n.command(.02)
        cid=self.send('navigate_to',location_id='Phong_Hop_1')
        self.pump()
        self.assertNotIn('REJECTED',self.statuses(cid))
        self.assertEqual(self.n.destination,'Phong_Hop_1')
    def test_stop_key_still_blocks_until_consumed(self):
        # Without a control tick the stop is still pending and must win.
        self.n.runtime.keys.stop_generation+=1
        cid=self.send('navigate_to',location_id='Phong_Hop_1')
        self.pump()
        self.assertIn('REJECTED',self.statuses(cid))
    def test_return_to_elevator_then_next_room(self):
        self.n.state['base_position_m'][:2]=semantic.SemanticNavigationTests.graph.nodes['DOOR_3']
        cid=self.send('navigate_to',location_id='Thang_May')
        self.pump()
        self.assertNotIn('REJECTED',self.statuses(cid))
        self.assertEqual(self.n.destination,'Thang_May')
        self.assertEqual(self.n.route_plan['waypoints'],['DOOR_3','NORTH','RIGHT_LANE','LOBBY','ENTRY'])
        # Arrive at the elevator, then a new trip is accepted from ARRIVED.
        self.n.state['base_position_m'][:2]=semantic.SemanticNavigationTests.graph.nodes['ENTRY']
        self.n.scheduler.transition('ARRIVED',self.n.now,'Destination reached')
        self.session.publish()
        self.assertIn('COMPLETED',self.statuses(cid))
        cid=self.send('navigate_to',location_id='Phong_Hop_4')
        self.pump()
        self.assertNotIn('REJECTED',self.statuses(cid))
        self.assertEqual(self.n.destination,'Phong_Hop_4')
    def test_blocker_people_via_bridge(self):
        import random
        from unittest.mock import patch
        from navigation import blocker_humans as bh
        cid=self.send('spawn_blocker')
        self.pump()
        self.assertIn('REJECTED',self.statuses(cid))  # harness controller has no USD stage helper
        self.n.blockers=bh.BlockerHumans(MagicMock(),self.n,rng=random.Random(5))
        with patch.object(bh,'build_person') as build:
            cid=self.send('spawn_blocker')
            self.pump()
        self.assertIn('COMPLETED',self.statuses(cid))
        done=[e for e in self.session.watcher.get_events_since(0)['events'] if e['metadata'].get('command_id')==cid and e['metadata']['status']=='COMPLETED']
        self.assertIn('Người #1',done[0]['metadata']['reason'])
        self.assertEqual(build.call_count,1)
        self.session.publish()
        self.assertEqual(self.session.bridge.snapshot['blocking_people'],1)
        cid=self.send('clear_blockers')
        self.pump()
        self.assertIn('COMPLETED',self.statuses(cid))
        self.session.publish()
        self.assertEqual(self.session.bridge.snapshot['blocking_people'],0)
    def test_room_and_fault(self):
        self.send('update_room_status',location_id='Phong_Hop_2',available=False)
        self.pump()
        self.assertFalse(self.n.location_registry.resolve('2')['available'])
        self.n.scheduler.state='FAULT'
        self.send('navigate_to',location_id='Phong_Hop_1')
        self.pump()
        self.assertEqual(self.n.scheduler.state,'FAULT')
        self.assertEqual(self.session.watcher.get_events_since(0)['events'][1]['metadata']['status'],'COMPLETED')

    def test_http_to_sim_thread_and_stop_backlog(self):
        import json
        from urllib.request import Request,urlopen
        import threading
        bridge=self.session.bridge
        original=self.n._activate_target
        called=[]
        def activate(*args,**kwargs):
            called.append(threading.get_ident())
            return original(*args,**kwargs)
        self.n._activate_target=activate
        req=Request(f'http://127.0.0.1:{bridge.port}/command',
                    data=b'{"command":"navigate_to","params":{"location_id":"Phong_Hop_5"}}',
                    headers={'Content-Type':'application/json'})
        with urlopen(req,timeout=2) as r: self.assertEqual(json.load(r)['status'],'QUEUED')
        self.assertFalse(called)
        self.pump()
        self.assertEqual(called,[threading.get_ident()])
        for i in range(4): self.send('navigate_to',location_id='Phong_Hop_2')
        self.send('stop')
        for i in range(5): self.pump()
        self.assertEqual(self.n.scheduler.state,'STOPPED')
        statuses=[e['metadata']['status'] for e in self.session.watcher.get_events_since(0)['events'] if e['event_type']=='COMMAND_STATUS']
        self.assertEqual(statuses.count('CANCELLED'),5)

    def test_avoidance_and_speed_guards(self):
        self.send('toggle_avoidance',enabled=False)
        self.pump()
        self.assertEqual(self.session.watcher.get_events_since(0)['events'][-1]['metadata']['status'],'REJECTED')
        self.send('set_speed',speed=.15)
        self.pump()
        self.assertEqual(self.n.config['local']['max_speed_m_s'],.15)

    def test_stop_during_planning(self):
        from threading import Event
        from unittest.mock import patch
        gate=Event()
        try:
            with patch('agent.runtime_session.prepare',side_effect=lambda *args:gate.wait(1)):
                self.send('navigate_to',location_id='Phong_Hop_1')
                self.session.before()
                self.send('stop')
                self.session.before()
                gate.set()
                self.assertIsNone(self.session.pending)
                self.assertIsNone(self.session.active)
                self.assertEqual(self.n.scheduler.state,'STOPPED')
        finally: gate.set()
