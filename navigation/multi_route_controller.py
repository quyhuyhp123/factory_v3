"""Single velocity-command source for mandatory, ordered V2 route segments."""
import json,logging,math,time
from navigation.route_graph import DirectedRouteGraph
from navigation.semantic_locations import Locations
from collections import deque
from pathlib import Path
from navigation.patrol_controller import PatrolController,ROOT,validate_navigation
from navigation.route_manager import RouteManager
from navigation.route_scheduler import RouteScheduler
from navigation.route_graph import heading,is_corner
from navigation.local_planner import LocalPlanner,pose,wrap
from navigation.global_planner import NoValidPath
from navigation.lane_map import segment_distance
from navigation.speed_profile import load_speed_profile
ELEVATOR_LOCATION='Thang_May'  # configs/semantic_locations.json, target node ENTRY

class MultiRouteController(PatrolController):
    def __init__(self,runtime):
        super().__init__(runtime)
        self.route_manager=RouteManager(runtime.factory_cfg)
        settings=json.loads((ROOT/'configs/patrol_route_settings.json').read_text())
        if settings.get('version')!=1 or settings.get('factory_id')!='v2': raise ValueError('Route settings factory/version mismatch')
        if settings.get('source_factory_sha256')!=runtime.factory_cfg['source_factory_sha256'] or settings.get('factory_usd')!=runtime.factory_cfg['factory_usd']: raise ValueError('Route settings/source identity mismatch')
        self.scheduler=RouteScheduler(settings['schedule']); self.event_index=0
        self.route_mode=settings['route_mode']; self.alternate_first=settings['alternate_first']
        self.active_route=None; self.segment_index=0; self.edge=None; self.route_plan=None; self.route_complete_history=[]
        self.position_recovery=False
        self.velocity_history=deque(maxlen=30)
        self.config['safety']['reaction_latency_seconds']=.65
        self.speed_profile=load_speed_profile(); self.speed_limit=self.speed_profile['maximum_verified_m_s']
        self.config['local']['max_speed_m_s']=self.speed_profile['default_m_s']
        self.config['safety']['max_actual_speed_m_s']=self.speed_profile['max_actual_speed_m_s']
        self.reason='Select route, PREVIEW / VALIDATE, then START. No automatic start.'
        self.destination=None
        self.saved_patrol=None
        self.restoring=False
        self.pending_destination=None
        from navigation.blocker_humans import BlockerHumans
        self.blockers=BlockerHumans(runtime.stage,self)  # test people on the path (panel / bridge buttons)

    def navigate_to_location(self, location_id: str) -> None:
        """Start a verified one-way trip by name, using patrol motion control."""
        locations=getattr(self,'location_registry',None) or Locations(ROOT/'configs/semantic_locations.json', self.route_manager.data['nodes'])
        row=locations.resolve(location_id)
        provider=getattr(self,'availability_provider',locations.availability)
        if not provider(row): raise ValueError('Location unavailable')
        logging.info('[SEMANTIC_NAV] Requested %s resolved to %s',location_id,row['location_id'])
        if self.runtime.fault: raise ValueError('Runtime fault latched')
        if self.active_route and not self.destination and self.scheduler.state in ('MOVING_SEGMENT','MOVING_TO_EXIT','APPROACHING_TURN','TURNING'):
            self.pending_destination=row['location_id']
            self.selector.stop()
            self.scheduler.transition('SEMANTIC_HANDOVER',self.now,'Settling before semantic request')
            return
        if self.scheduler.state=='SEMANTIC_HANDOVER': raise ValueError('Handover already pending')
        self._activate_target(row['target_node'],row['location_id'])

    def _activate_target(self,target,label,restoring=False,prepared=None):
        if self.scheduler.state in ('FAULT','PAUSED','WAITING_FOR_CLEAR_PATH','REPLANNING') or self.runtime.fault:
            raise ValueError('Navigation inhibited: '+self.scheduler.state)
        if self.runtime.keys.stop_generation!=self.last_stop_generation or not self.runtime.timeline.is_playing():
            raise ValueError('Stop pending or simulation paused')
        state=self.runtime.policy.feedback.read_feedback()
        if math.hypot(*state['base_linear_velocity_world_m_s'][:2])>.12:
            raise ValueError('Stop and settle before route handover')
        self.refresh_obstacles(force=prepared is None)
        self.safety.stop_distance(0)
        if self.braking.get('checkpoint_sha256')!=self.runtime.loco_cfg['checkpoint_sha256']:
            raise ValueError('Braking checkpoint mismatch')
        status,reason=self.safety.check(state,[0,0,0],self.grid,self.detector.obstacles,self.sim_time-self.detector.timestamp)
        if status=='FAULT': self.fail(reason)
        if status: raise ValueError(reason)
        current=pose(state)[:2]
        if prepared is None:
            plan=DirectedRouteGraph(self.route_manager).plan_path_to_target(current,target,self.grid)
        else:
            grid,plan=prepared
            if self.grid is not grid or math.dist(plan['path'][0],current)>.04:
                raise ValueError('Map or pose changed during planning')
            if plan['edges'] and not plan['edges'][0]['grid'].segment_free(current,plan['path'][0]):
                raise ValueError('Unsafe path connection')
        if self.active_route and not self.destination:
            self.saved_patrol=(self.active_route,self.segment_index)
        self.selector.stop()
        self.selector.select('AUTO PATROL')
        self.destination=label
        self.restoring=restoring
        self.active_route=None
        self.return_only=False
        self.blocked_since=None
        self.segment_index=0
        self.route_plan=plan
        self.edge=None
        logging.info('[SEMANTIC_NAV] %s position=%s path=%s patrol=%s',label,current,plan['waypoints'],self.saved_patrol)
        if plan['edges']: self.begin_edge(state,plan['edges'][0])
        else: self._semantic_arrival(state)

    def resume_patrol(self) -> None:
        """Rejoin the saved patrol at its next waypoint via verified edges."""
        if not self.saved_patrol: raise ValueError('No suspended patrol')
        rid,index=self.saved_patrol
        self._activate_target(self.route_manager.data['routes'][rid]['ordered_nodes'][index+1],rid,True)

    def _semantic_arrival(self,state):
        self.selector.stop()
        self.edge=None
        if self.restoring:
            rid,index=self.saved_patrol
            try: plan=self.route_manager.validate(self.grid,rid)
            except NoValidPath as exc:
                self.stop(str(exc)); return
            self.active_route=rid
            self.route_plan=plan
            self.segment_index=index
            self.saved_patrol=None
            self.destination=None
            self.restoring=False
            self.finish_edge(state)
        else:
            self.scheduler.transition('ARRIVED',self.now,'Destination reached')
            self.reason='Destination reached: '+self.destination
            logging.info('[SEMANTIC_NAV] %s',self.reason)
    def selected_route(self,completed=None):
        return self.route_manager.route_id(self.route_mode,self.scheduler.completed if completed is None else completed,self.alternate_first)
    def select_route(self,mode,first=None):
        # ARRIVED = standing at a semantic destination (e.g. back at the elevator).
        if self.scheduler.state not in ('IDLE','STOPPED','ARRIVED'): raise ValueError('STOP before changing route')
        if math.hypot(*self.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12: raise ValueError('Settle before route change')
        if (first or self.alternate_first) not in self.route_manager.data['routes']: raise ValueError('Unknown first alternate route')
        self.route_manager.route_id(mode,0,first or self.alternate_first)
        self.route_mode=mode; self.alternate_first=first or self.alternate_first; self.path=[]; self.edge=None; self.active_route=None; self.route_plan=None
    def validate_route(self):
        if self.destination and self.scheduler.state not in ('ARRIVED','STOPPED','IDLE'):
            raise ValueError('Stop semantic navigation before previewing patrol')
        self.refresh_obstacles(force=True)
        ids=list(self.route_manager.data['routes']) if self.route_mode=='alternate' else [self.selected_route()]
        for rid in ids: self.route_manager.validate(self.grid,rid)
        self.route_plan=self.route_manager.plans[self.selected_route()]; self.path=self.route_plan['path']
        self.reason='VALID route geometry; physical completion not implied'
        return self.route_plan
    def validate_points(self,a=None,b=None): return self.validate_route()
    def start(self,prepared=None):
        if self.scheduler.state=='FAULT': raise ValueError('Acknowledge FAULT before START')
        if not self.runtime.timeline.is_playing(): raise ValueError('Play simulation before START')
        if math.hypot(*self.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12: raise ValueError('Stop/settle before START')
        entry=self.route_manager.data['nodes']['ENTRY']
        if math.dist(pose(self.runtime.last_state)[:2],entry)>.2: raise ValueError('Robot must be at verified ENTRY')
        self.safety.stop_distance(0)
        if self.braking.get('checkpoint_sha256')!=self.runtime.loco_cfg['checkpoint_sha256']: raise ValueError('Braking checkpoint mismatch')
        if prepared is None: self.validate_route()
        else:
            grid,plan=prepared
            if grid is not self.grid or plan['route_id']!=self.selected_route(): raise ValueError('Stale patrol plan')
            self.route_plan=plan
        self.destination=None; self.saved_patrol=None; self.restoring=False; self.selector.select('AUTO PATROL'); self.scheduler.start(self.now)
        self.active_route=None; self.edge=None; self.return_only=False; self.blocked_since=None
        self.route_complete_history=[]; self.cycle_durations=[]
        self.last_stop_generation=self.runtime.keys.stop_generation
    def begin_cycle(self,state):
        if math.dist(pose(state)[:2],self.route_manager.data['nodes']['ENTRY'])>.2:
            raise NoValidPath('ENTRY displaced before cycle start; return safely to ENTRY')
        self.active_route=self.selected_route(); self.route_plan=self.route_manager.validate(self.grid,self.active_route)
        self.segment_index=0; self.edge=None; self.cycle_start=self.now
        self.begin_edge(state)
    def begin_edge(self,state,prepared=None):
        begin=time.perf_counter()
        previous=self.edge
        rid,index=self.route_plan["refs"][self.segment_index] if self.destination else (self.active_route,self.segment_index)
        edge=prepared or self.route_manager.edge(self.grid,rid,index,pose(state)[:2])
        holding=bool(previous and previous['id']==edge['id'] and self.local.position_reached and math.dist(pose(state)[:2],edge['goal'])<.5)
        if not holding: self.position_recovery=False
        self.edge=edge
        self.scheduler.goal=self.edge['end_node']
        dense=[self.edge['path'][0]]
        for a,b in zip(self.edge['path'],self.edge['path'][1:]):
            count=max(1,math.ceil(math.dist(a,b)/.2))
            dense.extend([(a[0]+(b[0]-a[0])*j/count,a[1]+(b[1]-a[1])*j/count) for j in range(1,count+1)])
        self.local.reset(dense); self.path=self.route_plan['path']; self.movement_started=self.now
        self.local.position_reached=holding
        self.progress_time=self.now; self.best_distance=math.dist(pose(state)[:2],self.edge['goal']); self.progress_yaw=pose(state)[2]
        self.planner_latency_ms=(time.perf_counter()-begin)*1000
        self.scheduler.transition('MOVING_TO_EXIT' if self.return_only or self.segment_index==len(self.route_plan['edges'])-1 else 'MOVING_SEGMENT',self.now)
    def resume(self):
        if not self.runtime.timeline.is_playing(): raise ValueError('Play simulation first')
        if self.scheduler.state=='PAUSED' and self.scheduler.saved_state in ('ARRIVED','SEMANTIC_HANDOVER'):
            self.stop('Explicit destination or resume_patrol required'); return
        self.scheduler.resume(self.now); self.selector.stop(); self.blocked_since=None
        self.movement_started=self.now; self.progress_time=self.now
        self.last_stop_generation=self.runtime.keys.stop_generation
    def return_to_elevator(self):
        """Walk back to the elevator (ENTRY) over the verified door -> elevator legs.
        A running patrol is settled first through the semantic handover."""
        if self.scheduler.state=='FAULT': raise ValueError('Acknowledge FAULT before returning to the elevator')
        if math.dist(pose(self.runtime.last_state)[:2],self.route_manager.data['nodes']['ENTRY'])<.13:
            self.stop('Already at the elevator'); return
        if self.scheduler.state=='PAUSED': self.stop('Return to elevator requested')
        self.navigate_to_location(ELEVATOR_LOCATION)
    def return_to_a(self): self.return_to_elevator()
    def finish_edge(self,state):
        self.segment_index+=1
        if self.segment_index<len(self.route_plan['edges']):
            try: self.begin_edge(state)
            except NoValidPath as exc:
                self.wait(str(exc)); return True
            return False
        if math.dist(pose(state)[:2],self.route_manager.data['nodes'][self.route_plan['waypoints'][-1]])>self.config['local']['position_tolerance_m']:
            self.fail('Exit position not settled'); return True
        self.selector.stop()
        if self.destination:
            self._semantic_arrival(state); return True
        if self.return_only:
            self.scheduler.transition('STOPPED',self.now,'RETURN TO ENTRY complete'); self.return_only=False
        else:
            self.route_complete_history.append({'route_id':self.active_route,'completed_at':self.now,'ordered_segments':[e['id'] for e in self.route_plan['edges']]})
            self.cycle_durations.append(self.now-self.cycle_start); self.scheduler.transition('STOPPED',self.now,'Arrived at meeting room')
        self.reason='Destination reached'; self.edge=None; self.active_route=None; self.route_plan=None; self.path=[]; return True
    def command(self,dt):
        if self.scheduler.state=='SEMANTIC_HANDOVER' and self.runtime.keys.stop_generation!=self.last_stop_generation:
            self.pending_destination=None
            self.stop('Handover cancelled by stop key')
        if self.mode=='MANUAL':
            # X in MANUAL already zeroed the keyboard command. There is no AUTO
            # mission to pause, so consume it; otherwise it stays "pending" and
            # every later agent/semantic request is rejected indefinitely.
            self.last_stop_generation=self.runtime.keys.stop_generation
            return self.record(self.runtime.last_state,self.runtime.keys.tick(dt))
        if self.runtime.keys.stop_generation!=self.last_stop_generation:
            self.last_stop_generation=self.runtime.keys.stop_generation; self.pause('Stop key; explicit Resume required')
        self.runtime.keys.command=[0.,0.,0.]
        state=self.runtime.policy.feedback.read_feedback(); p=pose(state)
        self.velocity_history.append(state['base_linear_velocity_world_m_s'][:2]); velocity=[sum(v[i] for v in self.velocity_history)/len(self.velocity_history) for i in (0,1)]
        # Full-stride mean below 3 cm/s is standing sway, not a travel direction.
        # Otherwise fixed stopping-extra projects jitter 8 cm sideways forever.
        # Raw pose/tilt/velocity and all footprint/braking margins stay checked.
        if math.hypot(*velocity)<.03: velocity=[0.,0.]
        self.refresh_obstacles(); self.scheduler.update(self.now)
        early,reason=self.safety.check(state,[0,0,0],self.grid,self.detector.obstacles,self.sim_time-self.detector.timestamp,velocity)
        if early=='FAULT': self.fail(reason)
        status=self.scheduler.state
        if self.destination and early and early!='FAULT' and status not in ('ARRIVED','STOPPED','PAUSED','FAULT','IDLE'):
            if self.blocked_since is not None and self.now-self.blocked_since>self.scheduler.config['obstacle_wait_timeout_seconds']: self.fail('PATH_BLOCKED timeout')
            else: self.wait(early+': '+reason)
            return self.record(state,self.selector.stop())
        if status=='SEMANTIC_HANDOVER':
            if early:
                self.stop(reason)
            elif math.hypot(*state['base_linear_velocity_world_m_s'][:2])<=.12:
                label=self.pending_destination
                self.stop('Settled for semantic request')
                try: self.navigate_to_location(label)
                except ValueError as exc: self.stop(str(exc))
            return self.record(state,self.selector.stop())
        if status in ('IDLE','WAITING_START','CYCLE_COMPLETE','PAUSED','STOPPED','FAULT','ARRIVED'): return self.record(state,self.selector.stop())
        try:
            if status=='VALIDATING_ROUTE': self.begin_cycle(state)
            elif status in ('REPLANNING','WAITING_FOR_CLEAR_PATH'):
                if self.blocked_since is not None and self.now-self.blocked_since>self.scheduler.config['obstacle_wait_timeout_seconds']:
                    self.fail('PATH_BLOCKED timeout'); return self.record(state,self.selector.stop())
                if status=='WAITING_FOR_CLEAR_PATH' and self.sim_time-self.last_replan<1.: return self.record(state,self.selector.stop())
                self.last_replan=self.sim_time
                # Preserve the original per-leg deadline during obstacle retries.
                if self.edge is None: self.begin_cycle(state)
                else:
                    started=self.movement_started; self.begin_edge(state); self.movement_started=started
        except NoValidPath as exc:
            self.wait(str(exc)); return self.record(state,self.selector.stop())
        rid=self.route_plan['refs'][self.segment_index][0] if self.destination else self.active_route
        route=self.route_manager.route(rid)
        nodes=self.route_plan['waypoints']; i=self.segment_index; goal=self.edge['goal']
        final=i==len(nodes)-2; corner=not final and is_corner(self.route_manager.data['nodes'][nodes[i]],goal,self.route_manager.data['nodes'][nodes[i+2]])
        distance=math.dist(p[:2],goal)
        requested=min(self.config['local']['max_speed_m_s'],route['speed_limit_m_s'])
        self.local.config=dict(self.config['local'])
        self.local.config['max_speed_m_s']=requested
        if requested>.22 and (corner or final) and distance<1.2:
            self.local.config['max_speed_m_s']=min(requested,.22)
        self.local.config['max_yaw_rate']=route['turn_speed_limit_rad_s']; self.local.config['position_tolerance_m']=route['waypoint_tolerance_m']
        if not final and not corner and distance<route['waypoint_tolerance_m']:
            self.finish_edge(state); return self.command(dt)
        target_yaw=heading(goal,self.route_manager.data['nodes'][nodes[i+2]]) if corner else (route.get('arrival_heading_rad',0.) if final else None)
        if corner: target_yaw=route.get('heading_at_turns_rad',{}).get(nodes[i+1],target_yaw)
        desired,arrived,self.last_distance=self.local.command(state,[*goal,target_yaw],dt)
        if self.local.position_reached:
            if distance>route['waypoint_tolerance_m']: self.position_recovery=True
            if distance<route['waypoint_tolerance_m']*.65: self.position_recovery=False
            if self.position_recovery:
                # The verified policy gait is inactive below command norm 0.1.
                # Use a real bounded corrective step, not an ineffectual 0.05
                # velocity forever just outside tolerance. Safety still vets it.
                dx,dy=goal[0]-p[0],goal[1]-p[1]
                desired[:2]=[.12*(math.cos(p[2])*dx+math.sin(p[2])*dy)/distance,.12*(-math.sin(p[2])*dx+math.cos(p[2])*dy)/distance]
                arrived=False
        if arrived:
            finished=self.finish_edge(state)
            return self.record(state,self.selector.stop()) if finished else self.command(dt)
        self.deviation=min(segment_distance(p[:2],a,b) for a,b in zip(self.edge['path'],self.edge['path'][1:]))
        if self.now-self.movement_started>self.scheduler.config['movement_timeout_seconds']: self.fail('Movement timeout'); return self.record(state,self.selector.stop())
        if self.deviation>self.config['safety']['max_path_deviation_m']: self.fail('Route path deviation'); return self.record(state,self.selector.stop())
        if distance<self.best_distance-.04 or abs(wrap(p[2]-self.progress_yaw))>.08:
            self.best_distance=min(distance,self.best_distance); self.progress_time=self.now; self.progress_yaw=p[2]
        if self.now-self.progress_time>self.config['safety']['no_progress_seconds']: self.fail('No progress on mandatory segment'); return self.record(state,self.selector.stop())
        command=self.selector.auto(desired,dt,preserve_linear_direction=True)
        safety,reason=self.safety.check(state,command,self.edge['grid'],self.detector.obstacles,self.sim_time-self.detector.timestamp,velocity)
        if safety:
            if safety=='FAULT': self.fail(reason)
            else: self.wait(reason)
            return self.record(state,self.selector.stop())
        self.blocked_since=None
        phase='TURNING' if self.local.position_reached and corner else ('APPROACHING_TURN' if corner and distance<.6 else ('MOVING_TO_EXIT' if final else 'MOVING_SEGMENT'))
        if self.scheduler.state!=phase: self.scheduler.transition(phase,self.now)
        self.reason='Following '+self.edge['id']; return self.record(state,command)
    def snapshot(self):
        value=super().snapshot()
        if not hasattr(self,'route_manager'): return value
        rid=self.active_route or self.selected_route(); status=dict(self.route_manager.status.get(rid,{'status':'UNVALIDATED'}))
        if status.get('length_m'):
            speed=min(self.config['local']['max_speed_m_s'],self.route_manager.data['routes'][rid]['speed_limit_m_s'])
            status['estimated_travel_seconds']=status['length_m']/speed
        if getattr(self,'destination',None):
            value.update(navigation_mode='SEMANTIC',semantic_path=self.route_plan['waypoints'] if self.route_plan else [],remaining_waypoints=self.route_plan['waypoints'][self.segment_index+1:] if self.route_plan else [])
        value.update(destination=getattr(self,'destination',None),saved_patrol=getattr(self,'saved_patrol',None))
        value.update(route_mode=self.route_mode,selected_route=rid,next_route=self.selected_route(self.scheduler.completed+1),route_validation=status,current_segment=self.edge['id'] if self.edge else None,current_waypoint=self.edge['end_node'] if self.edge else None,route_history=self.route_complete_history,route_length_m=self.route_plan['length_m'] if self.route_plan else None)
        return value
    def reset_route_configuration(self):
        if self.scheduler.state not in ('IDLE','STOPPED'): raise ValueError('STOP before resetting route settings')
        self.select_route(next(iter(self.route_manager.data['routes'])))
        self.route_manager=RouteManager(self.runtime.factory_cfg)
        settings=json.loads((ROOT/'configs/patrol_route_settings.json').read_text())
        self.scheduler=RouteScheduler(settings['schedule']); self.event_index=0
        self.route_mode=settings['route_mode']; self.alternate_first=settings['alternate_first']
        self.reason='Route defaults restored; validate before START'
    def on_robot_reset(self):
        self.pending_destination=None; self.destination=None; self.saved_patrol=None; self.restoring=False
        self.edge=None; self.active_route=None; self.route_plan=None; self.path=[]; self.segment_index=0
        self.return_only=False; self.blocked_since=None; self.position_recovery=False; self.local.reset([]); self.velocity_history.clear()
        self.scheduler.goal='ENTRY'; self.reason='Robot reset to ENTRY; route cancelled, Manual takeover'
    def save(self,path=None):
        payload={'version':1,'factory_id':'v2','source_factory_sha256':self.runtime.factory_cfg['source_factory_sha256'],'route_mode':self.route_mode,'alternate_first':self.alternate_first,'schedule':self.scheduler.config,'routes':self.route_manager.data,'navigation':self.config}
        path=Path(path) if path else ROOT/'configs/patrol_route_user.json'
        if not path.resolve().is_relative_to(ROOT): raise ValueError('Save must stay within project')
        if path.exists(): (self.directory/'route_config_previous.json').write_bytes(path.read_bytes())
        path.write_text(json.dumps(payload,indent=2)); return path
    def load(self,path=None):
        from navigation.patrol_scheduler import validate_schedule
        if self.mode!='MANUAL' or self.scheduler.state not in ('IDLE','STOPPED'): raise ValueError('STOP and Manual before loading')
        path=Path(path) if path else ROOT/'configs/patrol_route_user.json'
        if not path.resolve().is_relative_to(ROOT): raise ValueError('Route config must stay under project root')
        payload=json.loads(path.read_text()); validate_schedule(payload['schedule'])
        manager=RouteManager(self.runtime.factory_cfg,payload['routes'])
        if payload.get('factory_id')!='v2' or payload.get('source_factory_sha256')!=self.runtime.factory_cfg['source_factory_sha256']: raise ValueError('Wrong factory route file')
        config=payload.get('navigation',self.config); validate_navigation(config,self.speed_limit)
        if config['safety']['reaction_latency_seconds']<.65: raise ValueError('Multi-route stride filter requires reaction latency >= 0.65 s')
        for rid in manager.data['routes']: manager.validate(self.grid,rid)
        self.route_manager=manager; self.select_route(payload['route_mode'],payload['alternate_first']); self.scheduler=RouteScheduler(payload['schedule']); self.event_index=0
        self.config=config; self.local=LocalPlanner(config['local']); self.safety.config=config['safety']
