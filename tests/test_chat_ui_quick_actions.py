import unittest
from agent.robot_bridge import RobotBridge
from agent.tools import RobotTools
from agent.event_watcher import EventWatcher
class QuickActions(unittest.TestCase):
    def test_real_http_stop_fences_late_request(self):
        b=RobotBridge(EventWatcher(),{'Phong_Hop_1':{'available':True},'Phong_Hop_2':{'available':True}},.22,port=0)
        b.start()
        self.addCleanup(b.close)
        t=RobotTools({'robot_bridge_url':f'http://127.0.0.1:{b.port}','http_timeout_seconds':1})
        token=t.read('/status')['motion_token']
        self.assertTrue(t.call('check_meeting_rooms',{},None,'rooms')['rooms'])
        for r in ('Phong_Hop_1','Phong_Hop_2'):
            self.assertEqual(t.call('navigate_to_location',{'location_id':r},token,r)['status'],'QUEUED')
        self.assertEqual(t.call('stop',{},None,'stop')['status'],'QUEUED')
        self.assertEqual(b.next_command()[1],'stop')
        with self.assertRaisesRegex(ValueError,'expired'):
            t.call('navigate_to_location',{'location_id':'Phong_Hop_2'},token,'late')
