import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from urllib.request import Request,urlopen
from urllib.error import HTTPError
from agent.event_watcher import EventWatcher
from agent.robot_bridge import RobotBridge

class HTTPTests(unittest.TestCase):
    def setUp(self):
        self.b=RobotBridge(EventWatcher(),{'Phong_Hop_1':{'available':True}},.22,port=0,capacity=1)
        self.b.start()
        self.addCleanup(self.b.close)
        self.url=f'http://127.0.0.1:{self.b.port}'
    def get(self,path):
        with urlopen(self.url+path,timeout=2) as r: return json.load(r)
    def post(self,data,key=''):
        raw=data if isinstance(data,bytes) else json.dumps(data).encode()
        req=Request(self.url+'/command',data=raw,headers={'Content-Type':'application/json','Idempotency-Key':key})
        try:
            with urlopen(req,timeout=2) as r: return r.status,json.load(r)
        except HTTPError as err: return err.code,json.load(err)
    def test_endpoints(self):
        self.assertFalse(self.get('/status')['ready'])
        self.assertTrue(self.get('/rooms')['rooms'][0]['available'])
        with ThreadPoolExecutor(4) as pool:
            replies=list(pool.map(self.get,['/events?since=0']*8))
        self.assertTrue(all(r==replies[0] for r in replies))
    def test_stop_and_retry(self):
        cmd=dict(command='navigate_to',params={'location_id':'Phong_Hop_1'})
        status,receipt=self.post(cmd,'first')
        self.assertEqual(status,202)
        self.assertEqual(self.post(cmd,'first')[1],receipt)
        self.assertEqual(self.post(cmd)[0],429)
        self.assertEqual(self.post(dict(command='stop'))[0],202)
        self.assertEqual(self.b.next_command()[1],'stop')
        self.assertLess(self.b.next_command()[3],self.b.epoch)
    def test_bad_requests(self):
        for body in [b'{',[],dict(command='bad'),dict(command='start_patrol',params={'route_id':'room_1'}),dict(command='set_speed',params={'speed':True}),dict(command='navigate_to',params={'location_id':'unknown'})]:
            self.assertEqual(self.post(body)[0],400)
    def test_port_conflict(self):
        other=RobotBridge(EventWatcher(),{},.22,port=self.b.port)
        with self.assertRaises(OSError): other.start()

    def test_idempotency_conflict_and_shutdown(self):
        self.post(dict(command='stop'),'key')
        code,_=self.post(dict(command='set_speed',params={'speed':.15}),'key')
        self.assertEqual(code,400)
        port=self.b.port
        self.b.close()
        other=RobotBridge(EventWatcher(),{},.22,port=port)
        other.start()
        other.close()

    def test_shutdown_with_partial_request(self):
        import socket
        with socket.create_connection(('127.0.0.1',self.b.port),timeout=2) as client:
            client.sendall(b'GET /status HTTP/1.1\r\n')
            # Complete a second request while the first handler is still reading.
            self.assertFalse(self.get('/status')['ready'])
            self.b.close()
            self.assertFalse(self.b.thread.is_alive())
            self.assertFalse(self.b.server.connections)
