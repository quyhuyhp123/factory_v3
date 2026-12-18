"""Simulation-thread dispatch with a single pure graph-planning worker."""
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from agent.event_watcher import EventWatcher
from agent.robot_bridge import FETCH_COMMANDS, MOTION, VIRTUAL_DESTINATIONS, RobotBridge
from controllers.manipulation_objects import display_name
from navigation.route_graph import DirectedRouteGraph
from navigation.directions import plan_directions
from navigation.free_trip import plan_free_trip
from navigation.local_planner import pose
from navigation.semantic_locations import Locations

STILL_STATES = ('IDLE','STOPPED','ARRIVED')


def prepare(manager, grid, position, target, fixed=None):
    # `fixed` is the map without people: a person on the corridor does not
    # refuse the trip; the robot stops near them and asks to make way.
    return DirectedRouteGraph(manager).plan_path_to_target(position,target,grid,fixed)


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
        self.bridge=RobotBridge(self.watcher,rooms,nav.speed_limit,host,port,capacity=settings['command_capacity'])
        self.bridge.start()
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='route-plan')
        nav.location_registry=registry
        self.pending=self.active=None
        self.directions=None   # (item, future, pointing): a "chỉ đường" route being planned
        self.fetching=None     # the fetch_object command a FetchTask is running for
        self.budget=budget

    def result(self,item,status,reason='',data=None):
        cid,kind,params,_=item
        meta=dict(command_id=cid,command=kind,status=status,reason=reason)
        if data is not None: meta['result']=data
        self.watcher.emit_event('COMMAND_STATUS',self.bridge.snapshot,meta,f'{kind}: {status}',source='RobotBridge')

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
        if getattr(getattr(n.runtime,'fetch',None),'active',False) is True:
            raise ValueError('Robot đang mang đồ: STOP trước khi ra lệnh di chuyển khác')
        if item[1] in ('navigate_to','navigate_to_point') and getattr(getattr(n.runtime,'grasp',None),'busy',False) is True:
            # Walking off with the arm held out / at the desk pose: carry it with deliver_object instead.
            raise ValueError('Robot đang cầm chai: muốn mang chai tới đó thì dùng deliver_object (hoặc '
                             'deliver_object_to_point), muốn đưa chai cho người nhận thì dùng handover_object')
        if item[1] in ('navigate_to','deliver_object') and item[2]['location_id']!=VIRTUAL_DESTINATIONS.get(item[1]):
            row=self.registry.resolve(item[2]['location_id'])
            if not getattr(n,'availability_provider',self.registry.availability)(row): raise ValueError('Location unavailable')

    def dispatch(self,item):
        cid,kind,p,epoch=item
        n=self.nav
        if kind in MOTION and epoch!=self.bridge.epoch:
            self.result(item,'CANCELLED','Superseded by stop'); return
        # A fetch / delivery reports EXECUTING once FetchTask accepted it: the chat tool waiting for the first status
        # then hears a refusal (e.g. RL instead of SONIC) at once instead of "queued".
        if kind not in FETCH_COMMANDS: self.result(item,'EXECUTING')
        if kind=='stop':
            if getattr(self,'deferred',None) is not None:
                self.result(self.deferred,'CANCELLED','Stop'); self.deferred=None
            n.runtime.keys.clear('Agent stop')
            n.stop('Agent stop')
            self.cancel('Stop')
            if getattr(self,'directions',None) is not None:
                self.directions[1].cancel()
                self.result(self.directions[0],'CANCELLED','Stop'); self.directions=None
            greeting=getattr(n.runtime,'greeting',None)
            if greeting is not None and getattr(greeting,'active',False) is True:
                greeting.cancel()   # stop also ends a turn / step aside of a gesture
            fetch=getattr(n.runtime,'fetch',None)
            if getattr(fetch,'active',False) is True:
                fetch.cancel('Agent stop')   # a bottle already in the hand stays held
            if getattr(self,'fetching',None) is not None:
                self.result(self.fetching,'CANCELLED','Stop'); self.fetching=None
        elif kind in FETCH_COMMANDS:
            # Fetch an object and bring it to a desk, or to a person holding it out there
            # (controllers/fetch_task.py). The task drives navigation itself; its result is
            # reported when it ends (publish).
            self.allowed(item)
            fetch=getattr(n.runtime,'fetch',None)
            if fetch is None: raise ValueError('Mang đồ chỉ có trong mô phỏng MuJoCo')
            if self.active or self.pending or getattr(self,'fetching',None) is not None: raise ValueError('Motion busy')
            if not self.still(): raise ValueError('Hãy dừng robot đứng yên trước khi mang đồ')
            if kind=='deliver_object':
                reason=fetch.start(p['object_id'],deliver={'location_id':p['location_id'],'placement':p.get('placement')})
            elif kind=='deliver_object_to_point':
                reason=fetch.start(p['object_id'],deliver={'point':(float(p['x']),float(p['y']))})
            else:
                reason=fetch.start(p['object_id'],p['location_id'],source=p.get('from_location_id'))
            if reason: raise ValueError(reason)
            reply=getattr(fetch,'reply',None)   # what the robot will do (it has the bottle or not), said as is
            self.result(item,'EXECUTING',data={'reply':reply} if reply else None)
            self.fetching=item
            return
        elif kind=='handover_object':
            # Give the held object to the person in front (controllers/bottle_grasp.py hand_over):
            # the hand opens, the arm glides back down. Reported at once, like a bow.
            grasp=getattr(n.runtime,'grasp',None)
            if grasp is None: raise ValueError('Đưa đồ chỉ có trong mô phỏng MuJoCo')
            if getattr(getattr(n.runtime,'fetch',None),'active',False) is True:
                raise ValueError('Robot đang mang đồ: chờ tới nơi rồi mới đưa (hoặc STOP)')
            held=getattr(grasp,'holding',None)
            if not isinstance(held,dict): raise ValueError('Tay robot không cầm gì để đưa')
            if not self.still(): raise ValueError('Hãy dừng robot đứng yên trước khi đưa đồ')
            reason=grasp.hand_over()
            if reason: raise ValueError(reason)
            self.result(item,'COMPLETED',f"Robot đang mở tay đưa {display_name(held)} cho người nhận.")
            return
        elif kind in MOTION:
            self.allowed(item)   # also refuses while a fetch started elsewhere (control panel) runs
            draining=getattr(self,'draining',None)
            if self.active or self.pending or (draining and not draining.done()): raise ValueError('Motion busy')
            greeting=getattr(n.runtime,'greeting',None)
            moving=math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12
            if (getattr(greeting,'active',False) is True) or moving:
                if getattr(self,'deferred',None) is not None and self.deferred is not item: raise ValueError('Motion busy')
                if greeting is not None: greeting.cancel()
                self.deferred=item   # run as soon as the robot stands still
                return
            target=self.registry.resolve(p['location_id'])['target_node'] if kind=='navigate_to' else None
            plan_kind,label=kind,p.get('location_id')
            goal=goal_yaw=None
            placement_mode=p.get('placement')
            display_override=None
            pos=tuple(n.runtime.last_state['base_position_m'][:2])
            if getattr(n,'free_planning',False):
                # Free planning: from wherever the robot is, straight to the goal pose.
                if kind=='navigate_to_point':
                    goal,label=(float(p['x']),float(p['y'])),f"Diem ({p['x']:.1f}, {p['y']:.1f})"
                else:
                    if hasattr(n,'resolve_semantic_goal') and label:
                        goal,goal_yaw,display_override,placement_mode=n.resolve_semantic_goal(label,placement_mode,pos)
                    else:
                        goal,goal_yaw=n.goal_for_node(target)
                plan_kind='free'
            elif kind=='navigate_to_point': raise ValueError('Point goals need free planning (scanned map)')
            if n.mode=='MANUAL':
                if math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12:
                    raise ValueError('Settle before automatic motion')
                # The ordinary AUTO idle cycle maintains fresh detector feedback
                # while the worker checks geometry. It outputs zero velocity.
                n.stop('Preparing agent route')
                n.selector.select('AUTO PATROL')
            grid=n.grid
            if plan_kind=='free':
                future=self.pool.submit(plan_free_trip,grid,pos,goal,goal_yaw,label,n.pass_extra(),n.fixed_grid(),lambda: n.grid,
                                        speed=n.config['local']['max_speed_m_s'],
                                        gait_gap=n.gait_gap() if hasattr(n,'gait_gap') else 0.,
                                        escape_clearance=n.escape_clearance() if hasattr(n,'escape_clearance') else .10)
            else:
                future=self.pool.submit(prepare,n.route_manager,grid,pos,target,n.fixed_grid() if hasattr(n,'fixed_grid') else None)
            self.pending=(item,future,grid,target,n.runtime.keys.stop_generation,n.scheduler.state,n.route_manager,plan_kind,label,goal,goal_yaw,placement_mode,display_override)
            return
        elif kind=='update_room_status':
            row=self.registry.resolve(p['location_id'])
            row['available']=p['available']
            rooms=self.bridge.rooms.copy()
            rooms[row['location_id']]=dict(row,status_source='operator',last_updated=time.time())
            self.bridge.rooms=rooms
        elif kind=='set_speed':
            if n.runtime.fault or n.scheduler.state=='FAULT' or not .12<=p['speed']<=n.speed_limit: raise ValueError('Speed inhibited')
            if hasattr(n,'set_speed'): n.set_speed(p['speed'])
            else: n.config['local']['max_speed_m_s']=p['speed']
        elif kind=='toggle_avoidance':
            raise ValueError('Runtime has mandatory collision checks and no optional avoidance switch')
        elif kind in ('bow_greet','bow'):
            greeting=getattr(n.runtime,'greeting',None)
            if greeting is None: raise ValueError('Hành động cúi chào hiện chỉ hỗ trợ trong mô phỏng MuJoCo')
            if n.runtime.fault or n.scheduler.state=='FAULT': raise ValueError('Robot đang có lỗi an toàn')
            if n.scheduler.state not in ('IDLE','STOPPED','ARRIVED') or math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.15:
                raise ValueError('Hãy dừng robot đứng yên trước khi cúi chào')
            greeting.bow_greet(arm=(kind=='bow_greet'))
            self.result(item,'COMPLETED','Robot đang cúi chào khách.' if kind=='bow_greet' else 'Robot đang cúi người chào.')
            return
        elif kind=='give_directions':
            # "Chỉ đường": plan the walk from where the robot stands (worker thread), describe it and
            # point the way. The robot does not travel; see poll_directions.
            if getattr(self,'directions',None) is not None: raise ValueError('Robot đang tính đường cho một yêu cầu chỉ đường khác')
            if n.runtime.fault or n.scheduler.state=='FAULT': raise ValueError('Robot đang có lỗi an toàn')
            if getattr(n,'zone_map',None) is None or not getattr(n,'free_planning',False):
                raise ValueError('Chỉ đường cần bản đồ quét (free planning)')
            row=self.registry.resolve(p['location_id'])
            lid=row['location_id']
            x,y,yaw=pose(n.runtime.last_state)
            goal,goal_yaw,_,mode=n.resolve_semantic_goal(lid,p.get('placement'),(x,y))
            zone=n.zone_map.zones.get(lid,{})
            target=dict(location_id=lid,display_name=row.get('display_name') or zone.get('display_name') or lid,
                        zone_kind=zone.get('kind'),placement=mode)
            # Pointing needs the gesture layer and a robot standing still; otherwise words only.
            pointing=(getattr(n.runtime,'greeting',None) is not None and self.still())
            future=self.pool.submit(plan_directions,n.fixed_grid(),n.zone_map,(x,y),yaw,goal,goal_yaw,target,pointing)
            self.directions=(item,future,pointing)
            return
        elif kind in ('spawn_box','clear_boxes'):
            boxes=getattr(n,'boxes',None)
            if boxes is None: raise ValueError('Thùng hàng chỉ có trong mô phỏng MuJoCo')
            if kind=='clear_boxes':
                self.result(item,'COMPLETED',f'Đã bỏ {boxes.clear()} thùng hàng.'); return
            info=boxes.spawn(); x,y=info['position']
            self.result(item,'COMPLETED',f"Thùng #{info['index']} đặt tại ({x:.1f}, {y:.1f}) trên đường robot đi."); return
        elif kind in ('spawn_blocker','clear_blockers'):
            people=getattr(n,'blockers',None)
            if people is None: raise ValueError('Người cản đường chỉ có trong mô phỏng multi-route')
            if kind=='clear_blockers':
                self.result(item,'COMPLETED',f'Đã bỏ {people.clear()} người cản đường; robot tự đi tiếp.')
                return
            info=people.spawn()
            x,y=info['position']
            note=('Robot sẽ tự đi vòng nếu còn chỗ, hoặc dừng cách khoảng 1.5 m và xin nhường đường.' if info['robot_idle']
                  else 'Robot sẽ dừng chờ; bấm "Bỏ người cản đường" để robot đi tiếp.')
            self.result(item,'COMPLETED',f"Người #{info['index']} ({'nam' if info['style']=='male' else 'nữ'}) "
                                          f"đứng tại ({x:.1f}, {y:.1f}). {note}")
            return
        self.result(item,'COMPLETED')

    def still(self):
        """Robot standing still, no trip planned or running, simulation playing."""
        n=self.nav
        return (not n.runtime.fault and n.scheduler.state in STILL_STATES and not self.pending and not self.active
                and not (getattr(getattr(n.runtime,'fetch',None),'active',False) is True)
                and n.runtime.timeline.is_playing()
                and math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])<=.15)

    def poll_directions(self):
        """Deliver a finished "chỉ đường" plan: start the pointing gesture and report the directions
        (COMMAND_STATUS COMPLETED, metadata.result) for the agent tool waiting on it."""
        pending=getattr(self,'directions',None)
        if pending is None or not pending[1].done(): return
        item,future,pointing=pending
        self.directions=None
        try: info=future.result()
        except ValueError as exc: self.result(item,'REJECTED',str(exc)); return
        except Exception as exc: self.result(item,'FAILED',str(exc)); return
        greeting=getattr(self.nav.runtime,'greeting',None)
        gestured=False
        grasp=getattr(self.nav.runtime,'grasp',None)
        hands_free=not (getattr(grasp,'busy',False) is True)
        if (pointing and hands_free and info.get('point_heading_rad') is not None and item[3]==self.bridge.epoch and self.still()
                and greeting is not None and not (getattr(greeting,'active',False) is True)):
            greeting.point_toward(info['point_heading_rad'],info.get('display_name',''))
            gestured=True
        info['robot_gesture']=('Robot quay về hướng cần đi, giơ tay chỉ đường rồi quay lại; robot không di chuyển tới đó.'
                               if gestured else 'Robot đứng yên, chỉ đường bằng lời; robot không di chuyển tới đó.')
        self.result(item,'COMPLETED',info.get('summary',''),data=info)

    def before(self):
        """Bounded non-waiting dispatch before the next control cycle."""
        self.poll_directions()
        deferred=getattr(self,'deferred',None)
        if deferred is not None and not self.pending:
            n=self.nav; greeting=getattr(n.runtime,'greeting',None)
            if deferred[3]!=self.bridge.epoch:
                self.deferred=None; self.result(deferred,'CANCELLED','Superseded by stop')
            elif not (getattr(greeting,'active',False) is True) and math.hypot(*n.runtime.last_state['base_linear_velocity_world_m_s'][:2])<=.12:
                self.deferred=None
                try: self.dispatch(deferred)
                except ValueError as exc: self.result(deferred,'REJECTED',str(exc))
                except Exception as exc: self.result(deferred,'FAILED',str(exc))
        for _ in range(self.budget):
            item=self.bridge.next_command()
            if not item: break
            try: self.dispatch(item)
            except ValueError as exc: self.result(item,'REJECTED',str(exc))
            except Exception as exc: self.result(item,'FAILED',str(exc))
            if item[1]=='stop': return
        if not self.pending: return
        item,future,grid,target,stop_generation,start_state,manager,plan_kind,label,goal,goal_yaw,placement_mode,display_override=self.pending
        n=self.nav
        if n.mode!='AUTO PATROL' or n.runtime.keys.stop_generation!=stop_generation or n.scheduler.state!=start_state or manager is not n.route_manager or item[3]!=self.bridge.epoch:
            self.cancel('Control state changed'); return
        if not future.done(): return
        self.pending=None
        try:
            self.allowed(item)
            plan=future.result()
            if grid is not n.grid: raise ValueError('Map changed')
            if plan_kind=='free':
                n._activate_target(target,label,prepared=(grid,plan),goal=goal,goal_yaw=goal_yaw,placement=placement_mode,display_name=display_override)
            else:
                n._activate_target(target,label,prepared=(grid,plan))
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
                  current_route=n.active_route,current_waypoint=n.scheduler.goal,location_id=location,
                  display_name=getattr(n,'destination_display_name',None) or room.get('display_name'),
                  current_zone=n.zone_map.locate(state['base_position_m'][:2]) if getattr(n,'zone_map',None) else None,
                  avoidance_state='UNAVAILABLE',safety_state='FAULT' if fault else phase if phase=='WAITING_FOR_CLEAR_PATH' else 'MONITORING',
                  emergency_stop=fault,reason=reason,sim_timestamp=n.sim_time,snapshot_timestamp=time.time(),snapshot_monotonic=time.monotonic(),
                  human_in_path=(phase=='WAITING_FOR_CLEAR_PATH' and (bool(getattr(n,'yielding_to',None)) or (('Human near' in reason or 'Predicted crossing' in reason) and human_blocks_leg(n,state['base_position_m'])))),patrol_arrived=arrived,
                  blocking_people=getattr(getattr(n,'blockers',None),'count',0))
        snap.update(behavior_state=getattr(n,'behavior',{}).get('state'),planning='free' if getattr(n,'free_planning',False) else 'routes',
                    perceived=n.perception_summary()[:8] if hasattr(n,'perception_summary') else [],
                    perception_source=getattr(n.detector,'mode',''),nearest_location=self.nearest_location(state['base_position_m']))
        self.bridge.snapshot=snap
        self.watcher.update(snap)
        # Behaviour-layer notices (greet, ask to make way / move a box, thanks).
        while getattr(n,'notices',None):
            note=n.notices.popleft()
            severity='WARNING' if note['kind'] in ('HUMAN_BLOCKING','OBJECT_BLOCKING','PATH_BLOCKED') else 'INFO'
            self.watcher.emit_event(note['kind'],snap,note['metadata'],note['message'],severity,'behavior')
        fetching=getattr(self,'fetching',None)
        fetch=getattr(n.runtime,'fetch',None)
        if fetching is not None and getattr(fetch,'active',None) is False:
            ok,message=fetch.result or (False,'Mang đồ không xong')
            self.result(fetching,'COMPLETED' if ok else 'FAILED',message)
            self.fetching=None
        if self.active:
            status='FAILED' if fault else 'COMPLETED' if phase=='ARRIVED' or arrived else 'CANCELLED' if phase in ('STOPPED','IDLE') or n.mode=='MANUAL' else None
            if status:
                self.result(self.active,status,reason)
                self.active=None

    def nearest_location(self,position):
        if not all(math.isfinite(v) for v in position[:2]): return None
        best=min(self.registry.names.values(),key=lambda r:math.dist(r['position'],position[:2]))
        return dict(location_id=best['location_id'],display_name=best.get('display_name'),distance_m=round(math.dist(best['position'],position[:2]),2))

    def close(self):
        with self.bridge.lock: self.bridge.closed=True
        self.nav.runtime.keys.clear('Bridge shutdown')
        self.nav.stop('Bridge shutdown')
        self.cancel('Shutdown')
        if getattr(self,'fetching',None) is not None:
            fetch=getattr(self.nav.runtime,'fetch',None)
            if fetch is not None: fetch.cancel('Bridge shutdown')
            self.result(self.fetching,'CANCELLED','Shutdown'); self.fetching=None
        if getattr(self,'directions',None) is not None:
            self.directions[1].cancel()
            self.result(self.directions[0],'CANCELLED','Shutdown'); self.directions=None
        while True:
            item=self.bridge.next_command()
            if not item: break
            self.result(item,'CANCELLED','Shutdown')
        self.bridge.close()
        self.pool.shutdown(wait=True,cancel_futures=True)
