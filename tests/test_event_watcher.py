import unittest
from concurrent.futures import ThreadPoolExecutor
from agent.event_watcher import EventWatcher

class WatcherTests(unittest.TestCase):
    def setUp(self):
        self.now=0.
        self.w=EventWatcher(capacity=5,clock=lambda:self.now)
    def events(self): return self.w.get_events_since(0)['events']
    def test_human_threshold_and_cooldown(self):
        s=dict(navigation_state='WAITING_FOR_CLEAR_PATH',human_in_path=False)
        self.w.update(s)
        self.now=3
        self.w.update(s)
        self.assertEqual([e['event_type'] for e in self.events()],['PATH_BLOCKED'])
        s['human_in_path']=True
        self.w.update(s)
        self.now=5.49
        self.w.update(s)
        self.assertEqual(len(self.events()),1)
        self.now=5.5
        self.w.update(s)
        self.assertIn('nhường đường',self.events()[-1]['message'])
        self.w.update({})
        self.w.update(s)
        self.now=9
        self.w.update(s)
        self.assertEqual(len(self.events()),2)
    def test_transitions(self):
        for bypass in ['ACTIVE','CANCELLED','SUCCEEDED']:
            self.w.update(dict(avoidance_state=bypass))
        self.now=12
        for bypass in ['ACTIVE','SUCCEEDED','SUCCEEDED']:
            self.w.update(dict(avoidance_state=bypass))
        self.w.update(dict(navigation_state='ARRIVED',display_name='Phòng họp 5'))
        self.assertEqual([e['event_type'] for e in self.events()],['BYPASS_STARTED','BYPASS_STARTED','BYPASS_DONE','ARRIVED'])
        self.assertIn('Phòng họp 5',self.events()[-1]['message'])
    def test_fault_changes(self):
        for reason in ['tilt','tilt','pose']:
            self.w.update(dict(navigation_state='FAULT',reason=reason))
        self.assertEqual(len(self.events()),2)
    def test_concurrent_history(self):
        def work(i):
            self.w.emit_event('TEST',{}, {},str(i))
            self.w.get_events_since(i)
        with ThreadPoolExecutor(4) as pool: list(pool.map(work,range(40)))
        page=self.w.get_events_since(0)
        self.assertTrue(page['history_truncated'])
        self.assertEqual([e['event_id'] for e in self.w.get_events_since(37)['events']],[38,39,40])
