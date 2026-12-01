"""Simulation-thread dispatch with a single pure graph-planning worker."""
import copy
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from agent.event_watcher import EventWatcher
from agent.robot_bridge import MOTION, RobotBridge
from navigation.route_graph import DirectedRouteGraph
from navigation.semantic_locations import Locations


def prepare(manager, grid, position, kind, target):
    if kind=='navigate_to':
        return DirectedRouteGraph(manager).plan_path_to_target(position,target,grid)
    manager=copy.copy(manager)
    manager.status,manager.plans={},{}
    return manager.validate(grid,target)


def vector(values):
    """Convert sensor feedback to strict JSON even during a feedback fault."""
    return [float(v) if math.isfinite(v) else None for v in values]


def human_blocks_leg(nav, position):
    """Require a human box ahead that overlaps the robot's swept path."""
    if not nav.edge: return False
    x,y=position[:2]
    gx,gy=nav.edge['goal']
    length=math.hypot(gx-x,gy-y)
    if length<1e-6: return False
    dx,dy=(gx-x)/length,(gy-y)/length
    for obj in nav.detector.obstacles:
        if obj['kind']!='human': continue
        lo,hi=obj['bounds']
        cx,cy=(lo[0]+hi[0])/2-x,(lo[1]+hi[1])/2-y
        hx,hy=(hi[0]-lo[0])/2,(hi[1]-lo[1])/2
        ahead=cx*dx+cy*dy
        span=hx*abs(dx)+hy*abs(dy)
        if ahead+span<0 or ahead-span>min(length,2.): continue
        if abs(cx*dy-cy*dx)<=nav.grid.map.radius+hx*abs(dy)+hy*abs(dx): return True
    return False


class AgentSession:
    def __init__(self, nav, host, port, budget=1):
        self.nav=nav
        registry=Locations(Path(__file__).resolve().parents[1]/'configs/semantic_locations.json',nav.route_manager.data['nodes'])
        self.registry=registry
        rooms={r['location_id']:dict(r,status_source='configuration',last_updated=time.time()) for r in registry.names.values()}
        settings=json.loads((Path(__file__).resolve().parents[1]/'configs/agent_bridge.json').read_text(encoding='utf8'))
        self.watcher=EventWatcher(capacity=settings['event_capacity'],cooldown=settings['cooldown_seconds'],
                                  threshold=settings['human_blocking_seconds'],cooldowns=settings['event_cooldown_seconds'])
        self.bridge=RobotBridge(self.watcher,rooms,nav.route_manager.data['routes'],nav.speed_limit,host,port,capacity=settings['command_capacity'])
        self.bridge.start()
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='route-plan')
        nav.location_registry=registry
        self.pending=self.active=None
        self.budget=budget

    def result(self,item,status,reason=''):
        cid,kind,params,_=item
        self.watcher.emit_event('COMMAND_STATUS',self.bridge.snapshot,dict(command_id=cid,command=kind,status=status,reason=reason),
                                f'{kind}: {status}',source='RobotBridge')

    def cancel(self,reason):
        if self.pending:
            self.pending[1].cancel()
            self.result(self.pending[0],'CANCELLED',reason)
            self.draining=self.pending[1]
            self.pending=None
        if self.active:
            self.result(self.active,'CANCELLED',reason)
            self.active=None

    def allowed(self,item):
        n=self.nav
        if item[3]!=self.bridge.epoch: raise ValueError('Superseded by stop')
        if n.runtime.fault or n.scheduler.state=='FAULT' or n.runtime.keys.stop_generation!=n.last_stop_generation:
            raise ValueError('Safety or stop pending')
        if n.scheduler.state not in ('IDLE','STOPPED','ARRIVED') or not n.runtime.timeline.is_playing():
            raise ValueError('Navigation busy or simulation paused')
        if item[1]=='navigate_to':
            row=self.registry.resolve(item[2]['location_id'])
            if not getattr(n,'availability_provider',self.registry.availability)(row): raise ValueError('Location unavailable')

    def dispatch(self,item):
        cid,kind,p,epoch=item
        n=self.nav
        if kind in MOTION and epoch!=self.bridge.epoch:
            self.result(item,'CANCELLED','Superseded by stop'); return
        self.result(item,'EXECUTING')
        if kind=='stop':
            n.runtime.keys.clear('Agent stop')
            n.stop('Agent stop')
            self.cancel('Stop')
        elif kind in MOTION:
            self.allowed(item)
            draining=getattr(self,'draining',None)
            if self.active or self.pending or (draining and not draining.done()): raise ValueError('Motion busy')
            target=self.registry.resolve(p['location_id'])['target_node'] if kind=='navigate_to' else p['route_id']
            if n.mode=='MANUAL':
                if math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12:
                    raise ValueError('Settle before automatic motion')
                # The ordinary AUTO idle cycle maintains fresh detector feedback
                # while the worker checks geometry. It outputs zero velocity.
                n.stop('Preparing agent route')
                n.selector.select('AUTO PATROL')
            grid=n.grid
            pos=tuple(n.runtime.last_state['base_position_m'][:2])
            future=self.pool.submit(prepare,n.route_manager,grid,pos,kind,target)
            self.pending=(item,future,grid,target,n.runtime.keys.stop_generation,n.scheduler.state,n.route_manager)
            return
        elif kind=='update_room_status':
            row=self.registry.resolve(p['location_id'])
            row['available']=p['available']
            rooms=self.bridge.rooms.copy()
            rooms[row['location_id']]=dict(row,status_source='operator',last_updated=time.time())
            self.bridge.rooms=rooms
        elif kind=='set_speed':
            if n.runtime.fault or n.scheduler.state=='FAULT' or not .12<=p['speed']<=n.speed_limit: raise ValueError('Speed inhibited')
            n.config['local']['max_speed_m_s']=p['speed']
        elif kind=='toggle_avoidance':
            raise ValueError('Runtime has mandatory collision checks and no optional avoidance switch')
        elif kind in ('spawn_blocker','clear_blockers'):
            people=getattr(n,'blockers',None)
            if people is None: raise ValueError('Người cản đường chỉ có trong mô phỏng multi-route')
            if kind=='clear_blockers':
                self.result(item,'COMPLETED',f'Đã bỏ {people.clear()} người cản đường; robot tự đi tiếp.')
                return
            info=people.spawn()
            x,y=info['position']
            note=('Robot đang đứng yên: lệnh đi qua chỗ này sẽ bị từ chối tới khi bỏ người.' if info['robot_idle']
                  else 'Robot sẽ dừng chờ; bấm "Bỏ người cản đường" để robot đi tiếp.')
            self.result(item,'COMPLETED',f"Người #{info['index']} ({'nam' if info['style']=='male' else 'nữ'}) "
                                          f"đứng tại ({x:.1f}, {y:.1f}). {note}")
            return
        self.result(item,'COMPLETED')

    def before(self):
        """Bounded non-waiting dispatch before the next control cycle."""
        for _ in range(self.budget):
            item=self.bridge.next_command()
            if not item: break
            try: self.dispatch(item)
            except ValueError as exc: self.result(item,'REJECTED',str(exc))
            except Exception as exc: self.result(item,'FAILED',str(exc))
            if item[1]=='stop': return
        if not self.pending: return
        item,future,grid,target,stop_generation,start_state,manager=self.pending
        n=self.nav
        if n.mode!='AUTO PATROL' or n.runtime.keys.stop_generation!=stop_generation or n.scheduler.state!=start_state or manager is not n.route_manager or item[3]!=self.bridge.epoch:
            self.cancel('Control state changed'); return
        if not future.done(): return
        self.pending=None
        try:
            self.allowed(item)
            plan=future.result()
            if grid is not n.grid: raise ValueError('Map changed')
            if item[1]=='navigate_to':
                n._activate_target(target,item[2]['location_id'],prepared=(grid,plan))
            else:
                check,why=n.safety.check(n.runtime.last_state,[0,0,0],grid,n.detector.obstacles,n.sim_time-n.detector.timestamp)
                if check=='FAULT': n.fail(why)
                if check: raise ValueError(why)
                n.select_route(target)
                n.start(prepared=(grid,plan))
            self.active=item
        except ValueError as exc: self.result(item,'REJECTED',str(exc))
        except Exception as exc: self.result(item,'FAILED',str(exc))

    def publish(self):
        """Detach primitive feedback fields; never traverse USD from HTTP."""
        n=self.nav
        state=n.runtime.last_state
        phase=n.scheduler.state
        fault=bool(n.runtime.fault or phase=='FAULT')
        location=n.destination
        reason=str(n.runtime.fault or n.reason)
        room=self.bridge.rooms.get(location,{})
        arrived=phase=='STOPPED' and reason=='Destination reached'
        snap=dict(position=vector(state['base_position_m']),orientation=vector(state['base_orientation_wxyz']),
                  linear_velocity=vector(state['base_linear_velocity_world_m_s']),angular_velocity=vector(state['base_angular_velocity_world_rad_s']),
                  navigation_state=phase,navigation_mode='SEMANTIC' if location and n.mode!='MANUAL' else n.mode,
                  current_route=n.active_route,current_waypoint=n.scheduler.goal,location_id=location,display_name=room.get('display_name'),
                  avoidance_state='UNAVAILABLE',safety_state='FAULT' if fault else phase if phase=='WAITING_FOR_CLEAR_PATH' else 'MONITORING',
                  emergency_stop=fault,reason=reason,sim_timestamp=n.sim_time,snapshot_timestamp=time.time(),snapshot_monotonic=time.monotonic(),
                  human_in_path=(phase=='WAITING_FOR_CLEAR_PATH' and ('Human near' in reason or 'Predicted crossing' in reason) and human_blocks_leg(n,state['base_position_m'])),patrol_arrived=arrived,
                  blocking_people=getattr(getattr(n,'blockers',None),'count',0))
        self.bridge.snapshot=snap
        self.watcher.update(snap)
        if self.active:
            status='FAILED' if fault else 'COMPLETED' if phase=='ARRIVED' or arrived else 'CANCELLED' if phase in ('STOPPED','IDLE') or n.mode=='MANUAL' else None
            if status:
                self.result(self.active,status,reason)
                self.active=None

    def close(self):
        with self.bridge.lock: self.bridge.closed=True
        self.nav.runtime.keys.clear('Bridge shutdown')
        self.nav.stop('Bridge shutdown')
        self.cancel('Shutdown')
        while True:
            item=self.bridge.next_command()
            if not item: break
            self.result(item,'CANCELLED','Shutdown')
        self.bridge.close()
        self.pool.shutdown(wait=True,cancel_futures=True)
