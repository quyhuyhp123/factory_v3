"""Loopback HTTP transport. Request threads only see detached data and queues."""
import ipaddress
import json
import math
import queue
import socket
import threading
import time
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from controllers.manipulation_objects import VIRTUAL_DESTINATIONS

# Fetching an object to a desk or delivering it to a person (controllers/fetch_task.py): runs for minutes.
FETCH_COMMANDS = ('fetch_object','deliver_object','deliver_object_to_point')
MOTION = {'navigate_to','navigate_to_point',*FETCH_COMMANDS}
# Where the robot stops at a room (navigate_to / deliver_object placement).
PLACEMENTS = ('outside_door','inside','corridor')
SCHEMA = {'navigate_to':{'location_id':str}, 'stop':{},
          'navigate_to_point':{'x':(int,float),'y':(int,float)},
          'set_speed':{'speed':(int,float)}, 'toggle_avoidance':{'enabled':bool},
          'update_room_status':{'location_id':str,'available':bool},
          'bow_greet':{}, 'bow':{},
          # Giving directions: the robot stays in place, points the way and returns the route text.
          'give_directions':{'location_id':str},
          # Fetching an object (configs/manipulation.json) and putting it down at a desk: RL or SONIC.
          'fetch_object':{'object_id':str,'location_id':str},
          # ... or carrying it to a person (any location / map point) and holding it out there; then giving it.
          'deliver_object':{'object_id':str,'location_id':str},
          'deliver_object_to_point':{'object_id':str,'x':(int,float),'y':(int,float)},
          'handover_object':{},
          # Simulation test tools: put / remove uniformed people on the robot's path.
          'spawn_blocker':{}, 'clear_blockers':{}, 'spawn_box':{}, 'clear_boxes':{}}
# Optional parameters: allowed values, or None = any known location ID (rooms).
OPTIONAL_PARAMS = {'navigate_to': {'placement': PLACEMENTS},
                   'give_directions': {'placement': ('outside_door', 'inside')},
                   'fetch_object': {'from_location_id': None},
                   'deliver_object': {'placement': PLACEMENTS}}


def loopback_host(header):
    """True for a loopback Host header on any port (e.g. an SSH tunnel's local
    port). Non-loopback names are rejected to block DNS-rebinding writes."""
    if not header: return False
    name=header[1:].split(']',1)[0] if header.startswith('[') else header.rsplit(':',1)[0]
    if name.lower()=='localhost': return True
    try: return ipaddress.ip_address(name).is_loopback
    except ValueError: return False


class LoopbackServer(ThreadingHTTPServer):
    allow_reuse_address=False
    daemon_threads=False

    def __init__(self, address, handler):
        self.slots=threading.BoundedSemaphore(32)
        self.connections=set()
        self.connection_lock=threading.Lock()
        super().__init__(address,handler)

    def process_request(self, request, client_address):
        if not self.slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        with self.connection_lock:
            self.connections.add(request)
        try:
            super().process_request(request,client_address)
        except BaseException:
            self.release_request(request)
            raise

    def release_request(self, request):
        with self.connection_lock:
            self.connections.discard(request)
        self.slots.release()

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request,client_address)
        finally:
            self.release_request(request)

    def server_close(self):
        with self.connection_lock:
            clients=tuple(self.connections)
        for client in clients:
            try: client.shutdown(socket.SHUT_RDWR)
            except OSError: pass
        super().server_close()

    def server_bind(self):
        if hasattr(socket,'SO_EXCLUSIVEADDRUSE'):
            self.socket.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        super().server_bind()


class RobotBridge:
    def __init__(self, watcher, rooms, max_speed, host='127.0.0.1', port=8765, capacity=100):
        if not ipaddress.ip_address(host).is_loopback: raise ValueError('Loopback address required')
        if capacity<1: raise ValueError('Invalid capacity')
        self.host,self.port,self.watcher=host,port,watcher
        self.rooms,self.max_speed=rooms,max_speed
        self.commands=queue.PriorityQueue(capacity)
        self.lock=threading.Lock()
        self.cache=OrderedDict()
        self.sequence=self.epoch=0
        self.pending_stop=None
        self.closed=False
        self.snapshot={}
        self.server=self.thread=None

    def submit(self, body: dict, key: str='', motion_token: str | None=None) -> dict:
        """Validate and enqueue; retry keys are scoped to this bridge session."""
        if not isinstance(body,dict): raise ValueError('Expected JSON object')
        kind=body.get('command')
        params=body.get('params',{})
        if not isinstance(kind,str) or kind not in SCHEMA: raise ValueError('Unknown command')
        schema=SCHEMA[kind]
        opt=OPTIONAL_PARAMS.get(kind,{})
        if not isinstance(params,dict) or not schema.keys()<=params.keys()<=schema.keys()|opt.keys(): raise ValueError('Invalid parameters')
        for name,typ in schema.items():
            if not isinstance(params[name],typ) or (typ!=bool and isinstance(params[name],bool)):
                raise ValueError('Invalid '+name)
        for name,allowed in opt.items():
            if name in params and params[name] not in (self.rooms if allowed is None else allowed):
                raise ValueError('Invalid '+name)
        if 'speed' in params and not (math.isfinite(params['speed']) and 0.12<=params['speed']<=self.max_speed):
            raise ValueError('Outside verified speed limits')
        if 'x' in params and not all(math.isfinite(params[k]) and -50<=params[k]<=50 for k in ('x','y')):
            raise ValueError('Point outside the map')
        if ('location_id' in params and params['location_id'] not in self.rooms
                and params['location_id']!=VIRTUAL_DESTINATIONS.get(kind)): raise ValueError('Unknown location ID')
        if len(key)>128: raise ValueError('Retry key too long')
        with self.lock:
            if self.closed: raise RuntimeError('Bridge stopped')
            if key and key in self.cache:
                previous,result=self.cache[key]
                if previous!=body: raise ValueError('Retry key reused with different request')
                return result
            if kind in MOTION and motion_token is not None and motion_token!=self.motion_token:
                raise ValueError('Motion request expired after stop or restart')
            self.sequence+=1
            cid=f'cmd-{self.sequence:06d}'
            item=(cid,kind,params,self.epoch)
            if kind=='stop':
                self.epoch+=1
                if self.pending_stop: cid=self.pending_stop[0]
                else: self.pending_stop=item
            else:
                self.commands.put_nowait((0 if kind in MOTION else 1,self.sequence,item))
            result=dict(command_id=cid,status='QUEUED',success=True)
            if key:
                self.cache[key]=(body,result)
                if len(self.cache)>2048: self.cache.popitem(last=False)
            return result

    @property
    def motion_token(self) -> str:
        return f'{self.watcher.session_id}:{self.epoch}'

    def next_command(self):
        """Poll the stop channel first, then the bounded priority queue."""
        if not self.lock.acquire(blocking=False): return None
        try:
            if self.pending_stop:
                self.epoch+=1
                item,self.pending_stop=self.pending_stop,None
                return item
            try: return self.commands.get_nowait()[2]
            except queue.Empty: return None
        finally:
            self.lock.release()

    def start(self) -> None:
        """Bind the local listener and serve on a dedicated thread."""
        bridge=self
        class Handler(BaseHTTPRequestHandler):
            def setup(self):
                super().setup()
                self.connection.settimeout(2)
            def log_message(self,*args): pass
            def reply(self,code,data):
                raw=json.dumps(data,ensure_ascii=False,allow_nan=False).encode()
                self.send_response(code)
                self.send_header('Content-Type','application/json; charset=utf-8')
                self.send_header('Content-Length',str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            def do_GET(self):
                url=urlsplit(self.path)
                if url.path=='/status':
                    snap=bridge.snapshot
                    self.reply(200,dict(snap,motion_token=bridge.motion_token,ready=bool(snap),stale=time.monotonic()-snap.get('snapshot_monotonic',0)>1))
                elif url.path=='/rooms': self.reply(200,{'rooms':list(bridge.rooms.values())})
                elif url.path=='/events':
                    try:
                        since=int(parse_qs(url.query).get('since',['0'])[0])
                        if since<0: raise ValueError()
                    except ValueError: return self.reply(400,{'error':'Invalid cursor'})
                    self.reply(200,bridge.watcher.get_events_since(since))
                else: self.reply(404,{'error':'Unknown endpoint'})
            def do_POST(self):
                if self.path!='/command': return self.reply(404,{'error':'Unknown endpoint'})
                if self.headers.get_content_type()!='application/json': return self.reply(415,{'error':'Expected application/json'})
                # Reject browser cross-origin writes (including DNS rebinding).
                if self.headers.get('Origin') or not loopback_host(self.headers.get('Host')):
                    return self.reply(403,{'error':'Local native client required'})
                try:
                    size=int(self.headers.get('Content-Length',0))
                    if not 0<size<=8192: return self.reply(413,{'error':'Invalid body length'})
                    result=bridge.submit(json.loads(self.rfile.read(size)),self.headers.get('Idempotency-Key',''),self.headers.get('If-Motion-Token'))
                except queue.Full: return self.reply(429,{'error':'Queue full'})
                except RuntimeError as exc: return self.reply(503,{'error':str(exc)})
                except (ValueError,RecursionError,OverflowError) as exc: return self.reply(400,{'error':str(exc)})
                self.reply(202,result)
        server_type=LoopbackServer
        if ipaddress.ip_address(self.host).version==6:
            class IPv6Server(LoopbackServer):
                address_family=socket.AF_INET6
            server_type=IPv6Server
        self.server=server_type((self.host,self.port),Handler)
        self.port=self.server.server_port
        self.thread=threading.Thread(target=self.server.serve_forever,kwargs={'poll_interval':.05},name='robot-http',daemon=True)
        self.thread.start()

    def close(self) -> None:
        """Stop accepting requests and release the listening socket."""
        with self.lock: self.closed=True
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.thread.join()
