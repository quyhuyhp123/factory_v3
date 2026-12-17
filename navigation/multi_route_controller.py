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
from navigation.safety_supervisor import person_in_path,obstacle_in_path,near_path
from navigation.free_trip import plan_free_trip,path_length
from navigation.local_avoidance import LocalAvoidance
from navigation.lane_map import LaneMap,box_distance
from navigation.speed_profile import load_speed_profile
ELEVATOR_LOCATION='Thang_May'  # configs/semantic_locations.json, target node ENTRY

class MultiRouteController(PatrolController):
    # Defaults for instances built without __init__ (unit tests).
    free_planning=False; behavior_cfg={}; route_plan=None; edge=None; behavior={'state':None}; avoidance=None; avoid_mode='NOMINAL'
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
        self.speed_profile=load_speed_profile()
        # speed_limit = what the operator may select (panel / agent set_speed);
        # verified_speed = the ceiling that passed the route audit.
        self.verified_speed=self.speed_profile['maximum_verified_m_s']
        self.speed_limit=self.speed_profile['operator_max_m_s']
        self.config['local']['max_speed_m_s']=self.speed_profile['default_m_s']
        self.base_lookahead=self.config['local']['lookahead_m']
        self.config['safety']['max_actual_speed_m_s']=max(self.speed_profile['max_actual_speed_m_s'],1.3*self.speed_limit)
        self.reason='Select route, PREVIEW / VALIDATE, then START. No automatic start.'
        self.destination=None
        self.saved_patrol=None
        self.restoring=False
        self.pending_destination=None
        self.yielding_to=None
        # Free planning: any pose -> any goal over the scanned map (no fixed
        # route). 'routes' keeps the old mandatory corridor legs.
        self.free_planning=self.config.get('planning_mode','free')=='free' and self.free_space is not None
        from navigation.semantic_zones import SemanticZoneMap
        self.zone_map=SemanticZoneMap(self.free_space,self.grid.map.radius) if self.free_space is not None else None
        self.destination_placement=None
        self.destination_display_name=None
        pcfg=ROOT/'configs/perception.json'
        perception=json.loads(pcfg.read_text(encoding='utf8')) if pcfg.exists() else {}
        self.behavior_cfg=perception.get('behavior',{})
        avoid=perception.get('local_avoidance',{})
        self.avoidance=LocalAvoidance(avoid) if avoid.get('enabled') else None
        self.avoid_mode='NOMINAL'; self.avoid_map=None; self.avoid_key=None
        self.behavior={'state':None}; self.notices=deque(maxlen=50); self.greeted={}; self.detour_tried={}
        self.boxes=runtime.make_boxes(self) if hasattr(runtime,'make_boxes') else None
        if hasattr(runtime,'make_blockers'):
            self.blockers=runtime.make_blockers(self)
        else:
            from navigation.blocker_humans import BlockerHumans
            self.blockers=BlockerHumans(runtime.stage,self)  # test people on the path (panel / bridge buttons)

    def resolve_semantic_goal(self, location_id: str, placement=None, position=None):
        """Resolve a location_id + optional placement ('outside_door'|'inside'|'corridor') via SemanticZoneMap."""
        if self.zone_map is not None and location_id in self.zone_map.zones:
            pos = tuple(position) if position is not None else pose(self.runtime.last_state)[:2]
            res = self.zone_map.resolve_goal(location_id, placement, pos)
            return res["position"], res["arrival_heading_rad"], res["display_name"], res["placement"]
        locations = getattr(self, "location_registry", None) or Locations(ROOT / "configs/semantic_locations.json", self.route_manager.data["nodes"])
        row = locations.resolve(location_id)
        goal, yaw = self.goal_for_node(row["target_node"])
        return goal, yaw, row.get("display_name", row["location_id"]), placement or "outside_door"

    def navigate_to_location(self, location_id: str, placement=None) -> None:
        """Start a verified one-way trip by name, using patrol motion control."""
        locations=getattr(self,'location_registry',None) or Locations(ROOT/'configs/semantic_locations.json', self.route_manager.data['nodes'])
        row=locations.resolve(location_id)
        provider=getattr(self,'availability_provider',locations.availability)
        if not provider(row): raise ValueError('Location unavailable')
        logging.info('[SEMANTIC_NAV] Requested %s (placement=%s) resolved to %s',location_id,placement,row['location_id'])
        if self.runtime.fault: raise ValueError('Runtime fault latched')
        greeting=getattr(self.runtime,'greeting',None)
        moving=math.hypot(*self.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12
        if self.scheduler.state in ('IDLE','STOPPED','ARRIVED') and ((getattr(greeting,'active',False) is True) or moving):
            # Arrival greeting (side-step / bow) still running, or the robot is
            # still stepping: end it, let the robot settle, then start the trip.
            if greeting is not None: greeting.cancel()
            self.deferred_request=(row['location_id'],placement)
            self.reason=f'Settling before trip to {row["location_id"]}'; return
        if self.active_route and not self.destination and self.scheduler.state in ('MOVING_SEGMENT','MOVING_TO_EXIT','APPROACHING_TURN','TURNING'):
            self.pending_destination=row['location_id']; self.pending_placement=placement
            self.selector.stop()
            self.scheduler.transition('SEMANTIC_HANDOVER',self.now,'Settling before semantic request')
            return
        if self.scheduler.state=='SEMANTIC_HANDOVER': raise ValueError('Handover already pending')
        if self.free_planning and self.zone_map is not None and row['location_id'] in self.zone_map.zones:
            goal,goal_yaw,disp,mode=self.resolve_semantic_goal(row['location_id'],placement)
            self._activate_target(row['target_node'],row['location_id'],goal=goal,goal_yaw=goal_yaw,placement=mode,display_name=disp)
        else:
            self._activate_target(row['target_node'],row['location_id'])

    def set_speed(self,speed):
        """Operator speed (panel / agent): 0.12 .. operator ceiling (1.0 m/s)."""
        if not math.isfinite(speed) or not .12<=speed<=self.speed_limit+1e-9:
            raise ValueError(f'Speed must be 0.12 - {self.speed_limit:.2f} m/s')
        if self.scheduler.state=='FAULT' or self.runtime.fault: raise ValueError('Speed change inhibited during FAULT')
        self.config['local']['max_speed_m_s']=float(speed)
        verified=speed<=self.verified_speed+1e-9
        self.reason=f'Speed set to {speed:.2f} m/s' + ('' if verified else ' (UNVERIFIED above %.2f m/s)'%self.verified_speed)
        return verified

    def navigate_to_point(self,x,y,yaw=None,label=None,prepared=None):
        """Go to any map coordinate (free planning)."""
        if not self.free_planning: raise ValueError('Point goals need free planning (scanned map)')
        if self.runtime.fault: raise ValueError('Runtime fault latched')
        self._activate_target(None,label or f'Diem ({x:.1f}, {y:.1f})',prepared=prepared,goal=(float(x),float(y)),goal_yaw=yaw)

    def goal_for_node(self,node):
        return tuple(self.route_manager.data['nodes'][node]),self.route_manager.arrival_heading(node)

    def gait_gap(self):
        """Extra keep-right wall gap requested by the active locomotion controller (SONIC sways more)."""
        return float(getattr(getattr(self.runtime,'policy',None),'lane_extra_m',0.) or 0.)

    def escape_clearance(self):
        """Body clearance from which a free trip may start with an automatic ESCAPE leg."""
        return float(getattr(getattr(self.runtime,'policy',None),'escape_clearance_m',.10) or .10)

    def pass_extra(self):
        c=self.behavior_cfg
        return {'human':c.get('human_pass_clearance_m',.75),'object':c.get('object_pass_clearance_m',.2)}

    def plan_goal(self,position,goal,goal_yaw,label,allow_fixed=True,grid=None):
        return plan_free_trip(grid or self.grid,position,goal,goal_yaw,label,self.pass_extra(),self.fixed_grid(),lambda: self.grid,allow_fixed,
                              speed=self.config['local']['max_speed_m_s'],gait_gap=self.gait_gap(),escape_clearance=self.escape_clearance())

    def _activate_target(self,target,label,restoring=False,prepared=None,goal=None,goal_yaw=None,placement=None,display_name=None):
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
        current=pose(state)[:2]
        free=goal is not None or (self.free_planning and not restoring)
        if free and goal is None: goal,goal_yaw=self.goal_for_node(target)
        if prepared is None and free:
            plan=self.plan_goal(current,goal,goal_yaw,label)
        elif prepared is None:
            plan=DirectedRouteGraph(self.route_manager).plan_path_to_target(current,target,self.grid,self.fixed_grid())
        else:
            grid,plan=prepared
            if self.grid is not grid or math.dist(plan['path'][0],current)>.04:
                raise ValueError('Map or pose changed during planning')
            if plan['edges'] and not plan['edges'][0]['grid'].segment_free(current,plan['path'][0]):
                raise ValueError('Unsafe path connection')
        # A tight start spot is checked with the ESCAPE leg's relaxed footprint.
        check_grid=plan['edges'][0]['grid'] if plan['edges'] and plan['edges'][0].get('relaxed') else self.grid
        status,reason=self.safety.check(state,[0,0,0],check_grid,self.detector.obstacles,self.sim_time-self.detector.timestamp)
        if status=='FAULT': self.fail(reason)
        # A person close by is not a reason to refuse: the trip starts and the
        # robot waits there and asks them to make way.
        if status and not reason.startswith('Human near'): raise ValueError(reason)
        if self.active_route and not self.destination:
            self.saved_patrol=(self.active_route,self.segment_index)
        self.selector.stop()
        self.selector.select('AUTO PATROL')
        self.destination=label
        self.destination_placement=placement
        self.destination_display_name=display_name
        self.yielding_to=None; self.behavior={'state':None}; self.greeted={}; self.detour_tried={}
        self.avoid_mode='NOMINAL'; self.evade_cooldown=-1.; self.stuck_replans=0; self.human_near_since=None; self.said={}
        self.detour_target=None; self.last_arrival_route=None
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
            try: plan=self.route_manager.validate(self.grid,rid,self.fixed_grid())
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
        for rid in ids: self.route_manager.validate(self.grid,rid,self.fixed_grid())
        self.route_plan=self.route_manager.plans[self.selected_route()]; self.path=self.route_plan['path']
        self.reason='VALID route geometry; physical completion not implied'
        return self.route_plan
    def validate_points(self,a=None,b=None): return self.validate_route()
    def start(self,prepared=None):
        if self.scheduler.state=='FAULT': raise ValueError('Acknowledge FAULT before START')
        if not self.runtime.timeline.is_playing(): raise ValueError('Play simulation before START')
        if math.hypot(*self.runtime.last_state['base_linear_velocity_world_m_s'][:2])>.12: raise ValueError('Stop/settle before START')
        entry=self.route_manager.data['nodes']['ENTRY']
        if math.dist(pose(self.runtime.last_state)[:2],entry)>.2 or (self.free_planning and self.route_mode!='alternate'):
            node,label=self.patrol_shortcut()
            self.last_stop_generation=self.runtime.keys.stop_generation
            self._activate_target(node,label); return
        self.safety.stop_distance(0)
        if self.braking.get('checkpoint_sha256')!=self.runtime.loco_cfg['checkpoint_sha256']: raise ValueError('Braking checkpoint mismatch')
        if prepared is None: self.validate_route()
        else:
            grid,plan=prepared
            if grid is not self.grid or plan['route_id']!=self.selected_route(): raise ValueError('Stale patrol plan')
            self.route_plan=plan
        self.destination=None; self.saved_patrol=None; self.restoring=False; self.selector.select('AUTO PATROL'); self.scheduler.start(self.now)
        self.active_route=None; self.edge=None; self.return_only=False; self.blocked_since=None; self.yielding_to=None
        self.route_complete_history=[]; self.cycle_durations=[]; self.last_arrival_route=None
        self.last_stop_generation=self.runtime.keys.stop_generation
    def begin_cycle(self,state):
        if math.dist(pose(state)[:2],self.route_manager.data['nodes']['ENTRY'])>.2:
            raise NoValidPath('ENTRY displaced before cycle start; return safely to ENTRY')
        self.active_route=self.selected_route(); self.route_plan=self.route_manager.validate(self.grid,self.active_route,self.fixed_grid())
        self.segment_index=0; self.edge=None; self.cycle_start=self.now
        self.begin_edge(state)
    def begin_edge(self,state,prepared=None):
        begin=time.perf_counter()
        previous=self.edge
        rid,index=self.route_plan["refs"][self.segment_index] if self.destination else (self.active_route,self.segment_index)
        if prepared is None and self.route_plan.get('free'): prepared=self.route_plan['edges'][self.segment_index]
        edge=prepared or self.route_manager.edge(self.grid,rid,index,pose(state)[:2],self.fixed_grid())
        holding=bool(previous and previous['id']==edge['id'] and self.local.position_reached and math.dist(pose(state)[:2],edge['goal'])<.5)
        if not holding: self.position_recovery=False
        self.edge=edge
        self.scheduler.goal=self.edge['end_node']
        route_path=list(self.edge['path'])
        edges=self.route_plan['edges'] if self.route_plan.get('free') else []
        nxt=edges[self.segment_index+1] if self.segment_index+1<len(edges) else None
        if (nxt is not None and self.edge.get('hold_heading') is None and nxt.get('hold_heading') is None and len(route_path)>=2
                and abs(wrap(heading(route_path[-2],route_path[-1])-heading(nxt['path'][0],nxt['path'][1])))<.35):
            # Smooth joint (straight -> arc -> straight): let the follower see
            # past the end of this leg; the leg still ends at its goal.
            tail=[]; left=1.
            for a,b in zip(nxt['path'],nxt['path'][1:]):
                seg=math.dist(a,b)
                if seg>=left: tail.append((a[0]+(b[0]-a[0])*left/seg,a[1]+(b[1]-a[1])*left/seg)); break
                tail.append(tuple(b)); left-=seg
            route_path+=tail
        dense=[route_path[0]]
        for a,b in zip(route_path,route_path[1:]):
            count=max(1,math.ceil(math.dist(a,b)/.2))
            dense.extend([(a[0]+(b[0]-a[0])*j/count,a[1]+(b[1]-a[1])*j/count) for j in range(1,count+1)])
        through=bool(self.local.config.get('pass_through',False))
        self.local.reset(dense); self.path=self.route_plan['path']; self.movement_started=self.now
        # Arrived through a smooth joint: keep walking and steer onto this leg
        # (the follower still stops to turn if the heading error is large).
        if through and not holding: self.local.turning=False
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
        final_xy=self.route_plan['points'][-1] if self.route_plan.get('points') else self.route_manager.data['nodes'][self.route_plan['waypoints'][-1]]
        if math.dist(pose(state)[:2],final_xy)>self.config['local']['position_tolerance_m']:
            self.fail('Exit position not settled'); return True
        self.selector.stop()
        if self.destination:
            self._semantic_arrival(state); return True
        if self.return_only:
            self.scheduler.transition('STOPPED',self.now,'RETURN TO ENTRY complete'); self.return_only=False
        else:
            self.route_complete_history.append({'route_id':self.active_route,'completed_at':self.now,'ordered_segments':[e['id'] for e in self.route_plan['edges']]})
            self.cycle_durations.append(self.now-self.cycle_start); self.scheduler.transition('STOPPED',self.now,'Arrived at meeting room')
            self.last_arrival_route=self.active_route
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
        window=int(getattr(getattr(self.runtime,'policy',None),'velocity_window_steps',30) or 30)
        if self.velocity_history.maxlen!=window: self.velocity_history=deque(self.velocity_history,maxlen=window)
        self.velocity_history.append(state['base_linear_velocity_world_m_s'][:2]); velocity=[sum(v[i] for v in self.velocity_history)/len(self.velocity_history) for i in (0,1)]
        # Full-stride mean below 3 cm/s is standing sway, not a travel direction.
        # Otherwise fixed stopping-extra projects jitter 8 cm sideways forever.
        # Raw pose/tilt/velocity and all footprint/braking margins stay checked.
        if math.hypot(*velocity)<.03: velocity=[0.,0.]
        self.refresh_obstacles(); self.scheduler.update(self.now)
        self.recover_edge_contact(state,p[:2])
        envelope=velocity if getattr(getattr(self.runtime,'policy',None),'averaged_speed_envelope',False) is True else None
        if getattr(getattr(self.runtime,'fetch',None),'at_desk',False) is True:
            # Picking up / putting down at a desk (controllers/fetch_task.py): the robot stands inside
            # the desk's inflated footprint on purpose, moving slowly under the task's own pose
            # controller, so only its own state is monitored here (feedback, tilt, fall).
            early,reason=self.safety.vitals(state,self.sim_time-self.detector.timestamp)
        else:
            early,reason=self.safety.check(state,[0,0,0],self.monitor_grid(p[:2]),self.detector.obstacles,self.sim_time-self.detector.timestamp,velocity,
                                           path=self.followed_path(p),envelope_velocity=envelope)
        if early=='FAULT': self.fail(reason)
        status=self.scheduler.state
        evade=self.evade_step(p,status) if early!='FAULT' else None
        if evade is not None:
            # A person is walking into the robot: step aside first, then carry on.
            return self.record(state,self.selector.auto(evade,dt,preserve_linear_direction=False))
        if self.destination and early and early!='FAULT' and status not in ('ARRIVED','STOPPED','PAUSED','FAULT','IDLE'):
            if reason.startswith('Human near'):
                # Someone is standing right next to the robot: after 3 s, ask politely.
                self.human_near_since=getattr(self,'human_near_since',None) or self.now
                if self.now-self.human_near_since>3. and self.behavior.get('state')!='YIELD_HUMAN':
                    self.behavior={'state':'YIELD_HUMAN','label':'person','since':self.now}; self.notify('HUMAN_BLOCKING',label='person')
            else: self.human_near_since=None
            if not self.blocked_too_long(): self.wait(early+': '+reason)
            return self.record(state,self.selector.stop())
        if status=='SEMANTIC_HANDOVER':
            if early:
                self.stop(reason)
            elif math.hypot(*state['base_linear_velocity_world_m_s'][:2])<=.12:
                label=self.pending_destination; placement=getattr(self,'pending_placement',None)
                self.stop('Settled for semantic request')
                try: self.navigate_to_location(label,placement=placement)
                except ValueError as exc: self.stop(str(exc))
            return self.record(state,self.selector.stop())
        deferred=getattr(self,'deferred_request',None)
        if deferred and status in ('IDLE','STOPPED','ARRIVED'):
            greeting=getattr(self.runtime,'greeting',None)
            if not (getattr(greeting,'active',False) is True) and math.hypot(*state['base_linear_velocity_world_m_s'][:2])<=.12:
                self.deferred_request=None
                try: self.navigate_to_location(*deferred)
                except ValueError as exc: self.stop(str(exc))
            return self.record(state,self.selector.stop())
        if status in ('IDLE','WAITING_START','CYCLE_COMPLETE','PAUSED','STOPPED','FAULT','ARRIVED'): return self.record(state,self.selector.stop())
        try:
            if status=='VALIDATING_ROUTE': self.begin_cycle(state)
            elif status in ('REPLANNING','WAITING_FOR_CLEAR_PATH'):
                if self.blocked_too_long(): return self.record(state,self.selector.stop())
                if status=='WAITING_FOR_CLEAR_PATH' and self.sim_time-self.last_replan<self.behavior_cfg.get('retry_seconds',1.): return self.record(state,self.selector.stop())
                self.last_replan=self.sim_time
                if self.route_plan and self.route_plan.get('free'):
                    # Re-plan the whole trip from here with what the sensors see now:
                    # a way around may have opened, or the blocker may be gone.
                    # A failed re-plan (e.g. body pressed against a wall) keeps
                    # waiting; it must never escape as an exception (sim thread).
                    try: self.replan_free(state)
                    except ValueError as exc: self.wait(str(exc)); return self.record(state,self.selector.stop())
                # Preserve the original per-leg deadline during obstacle retries.
                elif self.edge is None: self.begin_cycle(state)
                else:
                    started=self.movement_started; self.begin_edge(state); self.movement_started=started
        except NoValidPath as exc:
            self.wait(str(exc)); return self.record(state,self.selector.stop())
        if self.behavior_step(state,p[:2],velocity):
            return self.record(state,self.selector.stop())
        if self.rejoin_lane_after_detour(state,p): return self.record(state,self.selector.stop())
        rid=self.route_plan['refs'][self.segment_index][0] if self.destination else self.active_route
        route=self.route_manager.route(rid)
        nodes=self.route_plan['waypoints']; i=self.segment_index; goal=self.edge['goal']
        # Semantic plans carry coordinates (REJOIN start/join are not graph nodes).
        points=self.route_plan.get('points') or [self.route_manager.data['nodes'][n] for n in nodes]
        final=i==len(nodes)-2; corner=not final and is_corner(points[i],goal,points[i+2])
        edges=self.route_plan['edges']; nxt=edges[i+1] if i+1<len(edges) else None
        if self.route_plan.get('free') and nxt is not None and not final:
            # Curved legs: compare the tangent at the end of this leg with the
            # start of the next one (an arc's chord is not its direction).
            ep=self.edge['path']; npth=nxt['path']
            corner=abs(wrap(heading(npth[0],npth[1])-heading(ep[-2],ep[-1])))>.5
        hold=self.edge.get('hold_heading')
        if hold is None and self.edge.get('id')=='ESCAPE' and getattr(getattr(self.runtime,'policy',None),'escape_sidestep',False) is True:
            # Controllers that drift several cm while turning in place (SONIC) back out
            # of the tight spot sideways, keeping the heading they have.
            hold=self.edge['hold_heading']=p[2]
        # A side-step keeps the lane heading: no turn at either end of it.
        if corner and (hold is not None or (nxt is not None and nxt.get('hold_heading') is not None)): corner=False
        distance=math.dist(p[:2],goal)
        turning=self.config.get('turning',{}) if rid=='FREE' else {}
        requested=min(self.config['local']['max_speed_m_s'],route['speed_limit_m_s'])
        if self.edge.get('speed_cap'): requested=min(requested,self.edge['speed_cap'])          # arc: yaw-rate x radius
        if hold is not None: requested=min(requested,turning.get('sidestep_speed_m_s',.25))
        self.local.config=dict(self.config['local'])
        self.local.config['max_speed_m_s']=requested
        corner_speed=turning.get('corner_speed_m_s',.22)
        if rid=='FREE':
            # Brake in time for what comes next: v^2 = v_next^2 + 2 a d (a = 0.35
            # m/s^2, gentle for the biped), reaching v_next 0.3 m before the joint.
            nxt_cap=None
            if corner or final: nxt_cap=corner_speed
            if nxt is not None:
                c=nxt.get('speed_cap') or (turning.get('sidestep_speed_m_s',.25) if nxt.get('hold_heading') is not None else None)
                if c: nxt_cap=c if nxt_cap is None else min(nxt_cap,c)
            if nxt_cap is not None:
                # A controller that reacts late (SONIC keeps its speed ~0.4 s) also needs
                # lag x v of extra room: v^2 + 2 a lag v = v_next^2 + 2 a (d - 0.3).
                lag=float(getattr(getattr(self.runtime,'policy',None),'stop_lead_s',0.) or 0.); acc=.35
                self.local.config['max_speed_m_s']=min(requested,-acc*lag+math.sqrt((acc*lag)**2+nxt_cap**2+2*acc*max(0.,distance-.3)))
        elif requested>corner_speed and (corner or final) and distance<1.2:
            self.local.config['max_speed_m_s']=min(requested,corner_speed)
        # Look further ahead when walking faster (the follower's speed is ~0.7 x
        # lookahead) - using the speed actually allowed here, so a fast robot
        # does not cut the corner it is braking for.
        self.local.config['lookahead_m']=max(getattr(self,'base_lookahead',self.local.config.get('lookahead_m',.3)),1.5*self.local.config['max_speed_m_s'])
        self.local.config['max_yaw_rate']=turning.get('yaw_rate_rad_s',route['turn_speed_limit_rad_s']); self.local.config['position_tolerance_m']=route['waypoint_tolerance_m']
        self.local.config['hold_heading']=hold
        # Smooth joint into the next leg of a free trip: walked through, not stopped at.
        # On an arc the look-ahead point leads the body by up to ~40 deg: steer while walking
        # instead of stopping on the curve to turn in place.
        if self.edge.get('arc'): self.local.config['turn_stop_rad']=1.0
        self.local.config['pass_through']=bool(rid=='FREE' and not final and not corner and hold is None and nxt is not None and nxt.get('hold_heading') is None)
        if self.edge.get('arc'):
            # Look ahead along the arc only so far that the target stays within
            # ~20 degrees of the heading (no stop-and-turn on the curve).
            self.local.config['lookahead_m']=max(.4,.75*self.edge['arc'])
        passed=False
        if not final and not corner and self.route_plan.get('free') and distance<.6:
            # Smooth joint: the leg is done once the robot is level with its end
            # (it may legitimately start into the next curve a little inside it).
            ep=self.edge['path']; a,b=ep[-2],ep[-1]; L=math.dist(a,b)
            if L>1e-6: passed=((p[0]-b[0])*(b[0]-a[0])+(p[1]-b[1])*(b[1]-a[1]))/L>=-.05
        if not final and not corner and (distance<route['waypoint_tolerance_m'] or passed):
            self.finish_edge(state); return self.command(dt)
        final_yaw=self.route_plan.get('goal_yaw') if self.route_plan.get('free') else (self.arrival_yaw(route,nodes[-1]) if final else None)
        target_yaw=heading(goal,points[i+2]) if corner else (final_yaw if final else None)
        if corner and self.route_plan.get('free') and nxt is not None: target_yaw=heading(nxt['path'][0],nxt['path'][1])
        if corner: target_yaw=route.get('heading_at_turns_rad',{}).get(nodes[i+1],target_yaw)
        desired,arrived,self.last_distance=self.local.command(state,[*goal,target_yaw],dt)
        if (corner and rid=='FREE' and not arrived and self.local.position_reached and target_yaw is not None
                and abs(wrap(target_yaw-p[2]))<self.local.config['heading_tolerance_rad']):
            arrived=True   # sharp corner: turned and in place -> carry on without the settle pause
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
        if self.now-self.movement_started>self.scheduler.config['movement_timeout_seconds']:
            if self.route_plan and self.route_plan.get('free'):
                # Waiting is bounded separately (give_up_seconds); end politely, no FAULT.
                self.notify('PATH_BLOCKED',label=''); self.stop('PATH_BLOCKED: trip took too long')
            else: self.fail('Movement timeout')
            return self.record(state,self.selector.stop())
        if self.deviation>self.config['safety']['max_path_deviation_m']:
            if not (self.route_plan and self.route_plan.get('free')):
                self.fail('Route path deviation'); return self.record(state,self.selector.stop())
            # Side-stepping (local avoidance) moved the robot off its line: new line from here.
            try: self.replan_free(state)
            except (NoValidPath,ValueError) as exc: self.wait(str(exc))
            return self.record(state,self.selector.stop())
        if distance<self.best_distance-.04 or abs(wrap(p[2]-self.progress_yaw))>.08:
            if distance<self.best_distance-.04: self.stuck_replans=0
            self.best_distance=min(distance,self.best_distance); self.progress_time=self.now; self.progress_yaw=p[2]
        if self.now-self.progress_time>self.config['safety']['no_progress_seconds']:
            if not (self.route_plan and self.route_plan.get('free')):
                self.fail('No progress on mandatory segment'); return self.record(state,self.selector.stop())
            # Free trip stuck (e.g. dodging a person who stays put): new plan from
            # here; after 3 fruitless re-plans give up politely (no FAULT).
            self.stuck_replans=getattr(self,'stuck_replans',0)+1
            if self.stuck_replans>3:
                self.stuck_replans=0; self.notify('PATH_BLOCKED',label=self.behavior.get('label') or '')
                self.stop('PATH_BLOCKED: no progress after re-planning'); return self.record(state,self.selector.stop())
            try: self.replan_free(state)
            except (NoValidPath,ValueError) as exc: self.wait(str(exc))
            self.progress_time=self.now
            return self.record(state,self.selector.stop())
        desired=self.apply_avoidance(p,velocity,desired,goal)
        command=self.selector.auto(desired,dt,preserve_linear_direction=True)
        safety,reason=self.safety.check(state,command,self.edge['grid'],self.detector.obstacles,self.sim_time-self.detector.timestamp,velocity,
                                        path=self.followed_path(p),envelope_velocity=envelope)
        if safety:
            if safety=='FAULT': self.fail(reason)
            else: self.wait(reason)
            return self.record(state,self.selector.stop())
        self.blocked_since=None
        phase='TURNING' if self.local.position_reached and corner else ('APPROACHING_TURN' if corner and distance<.6 else ('MOVING_TO_EXIT' if final else 'MOVING_SEGMENT'))
        if self.scheduler.state!=phase: self.scheduler.transition(phase,self.now)
        self.reason='Following '+self.edge['id']; return self.record(state,command)
    def recover_edge_contact(self,state,position):
        """Free trip whose full safety footprint drifted onto a wall/lane edge
        while the body is still clear: re-plan from here (the plan then starts
        with a slow ESCAPE leg) instead of latching a FAULT. A body within
        5 cm of something still faults through the normal monitor."""
        plan=self.route_plan
        if not (plan and plan.get('free')) or self.scheduler.state in ('IDLE','STOPPED','ARRIVED','PAUSED','FAULT'): return
        if (self.edge and self.edge.get('relaxed')) or self.grid.map.safe(position): return
        from navigation.free_space import RelaxedMap
        if not RelaxedMap(self.grid.map).safe(position,.05): return
        self.selector.stop()
        try: self.replan_free(state)
        except (NoValidPath,ValueError) as exc: self.wait('Edge contact, no escape: '+str(exc)); return
        self.reason='Footprint touched an edge: stepping clear (ESCAPE)'
    def avoidance_clearance(self):
        """clear(p, t): metres of room left for the footprint at point p, time t
        ahead. Static map + parked obstacles (exact), costmap occupancy, and
        moving people/objects at their predicted positions."""
        lane=self.grid.map; r=lane.radius; extra=self.avoidance.config.get('human_extra_m',.3)
        obstacles=self.detector.obstacles
        moving=[o for o in obstacles if o.get('dynamic')]
        still=[o for o in obstacles if not o.get('dynamic')]
        key=tuple((o.get('id'),tuple(v for b in o['bounds'] for v in b)) for o in still)
        if key!=self.avoid_key:
            self.avoid_map=LaneMap(lane.config,still,lane.floor,lane.free_space); self.avoid_key=key
        static=self.avoid_map; snap=getattr(self.detector,'costmap_snapshot',None)
        grid=snap.get('avoid_distance_m') if snap else None
        def clear(p,t):
            if not static.safe(p): return -1.
            c=math.inf
            if grid is not None:
                res=snap['resolution_m']; ix=int(math.floor(p[0]/res))-snap['origin_cell'][0]; iy=int(math.floor(p[1]/res))-snap['origin_cell'][1]
                if 0<=ix<grid.shape[0] and 0<=iy<grid.shape[1]: c=grid[ix,iy]-r
            for o in moving:
                (x0,y0),(x1,y1)=o['bounds']; vx,vy=o.get('velocity',[0.,0.])
                d=box_distance(p,[[x0+vx*t,y0+vy*t],[x1+vx*t,y1+vy*t]])-r-(extra if o.get('kind')=='human' else 0.)
                c=min(c,d)
            return c
        return clear
    def evade_step(self,p,status):
        if self.avoidance is None or status in ('IDLE','STOPPED','ARRIVED','PAUSED','FAULT') or not (self.route_plan and self.route_plan.get('free')): return None
        movers=[o for o in self.detector.obstacles if o.get('dynamic') and o.get('distance_m',math.inf)<=self.avoidance.config['activation_range_m']]
        if not movers: return None
        now=self.sim_time
        if now<getattr(self,'evade_cooldown',-1.): return None
        if self.avoid_mode=='EVADE' and now-getattr(self,'evade_since',now)>4.:
            self.evade_cooldown=now+3.; self.avoid_mode='NOMINAL'; return None   # 4 s max, then re-plan
        cmd=self.avoidance.evade(p,self.avoidance_clearance(),self.safety.stop_distance)
        if cmd is None:
            if self.avoid_mode=='EVADE': self.avoid_mode='NOMINAL'
            return None
        if self.avoid_mode!='EVADE': self.evade_since=self.sim_time
        for o in movers:
            if o.get('kind')=='human' and ('yield',o.get('id')) not in self.greeted:
                self.greeted[('yield',o.get('id'))]=self.sim_time; self.notify('YIELD_MOVING',label=o.get('label'))
        self.avoid_mode='EVADE'; self.reason='Local avoidance: EVADE (moving person approaching)'
        # Body-frame command for the policy.
        vx,vy=cmd[0],cmd[1]
        return [vx,vy,0.]
    def apply_avoidance(self,p,velocity,desired,goal):
        """Local avoidance on the path follower's command (see navigation/local_avoidance.py)."""
        if self.avoidance is None or not hasattr(self.detector,'obstacles'): return desired
        near=[o for o in self.detector.obstacles if o.get('distance_m',math.inf)<=self.avoidance.config['activation_range_m']]
        if not near or math.hypot(desired[0],desired[1])<1e-6:
            self.avoid_mode='NOMINAL'; return desired
        cmd,mode,_=self.avoidance.choose(p,desired,goal,self.avoidance_clearance(),self.safety.stop_distance)
        if mode=='YIELD':
            people=[o for o in near if o.get('dynamic') and o.get('kind')=='human']
            for o in people:
                if ('yield',o.get('id')) not in self.greeted: self.greeted[('yield',o.get('id'))]=self.sim_time; self.notify('YIELD_MOVING',label=o.get('label'))
        if mode!=self.avoid_mode: self.reason=f'Local avoidance: {mode}'
        self.avoid_mode=mode
        return cmd
    def blocked_too_long(self):
        """True once a wait has lasted too long. Free trips give up politely
        (STOPPED + PATH_BLOCKED notice, a new command is accepted at once);
        route trips keep the old latched PATH_BLOCKED fault."""
        if self.blocked_since is None: return False
        waited=self.now-self.blocked_since
        if self.route_plan and self.route_plan.get('free'):
            if waited<=self.behavior_cfg.get('give_up_seconds',180.): return False
            self.notify('PATH_BLOCKED',label=self.behavior.get('label') or '')
            self.behavior={'state':None}; self.stop('PATH_BLOCKED: gave up waiting for the way to clear'); return True
        if waited<=self.scheduler.config['obstacle_wait_timeout_seconds']: return False
        self.fail('PATH_BLOCKED timeout'); return True
    def replan_free(self,state):
        plan=self.route_plan
        new=self.plan_goal(pose(state)[:2],plan['goal'],plan['goal_yaw'],plan['label'])
        self.adopt_plan(state,new)
    def adopt_plan(self,state,plan):
        started=self.movement_started
        self.route_plan=plan; self.segment_index=0; self.edge=None; self.path=plan['path']
        if plan['edges']: self.begin_edge(state,plan['edges'][0])
        self.movement_started=started
    def followed_path(self,p):
        """Remaining planned path from the robot, when the robot is really on
        it (free trip, no side-stepping/evading, within 10 cm of the leg);
        None = predict along a straight line."""
        if not (self.edge and self.route_plan and self.route_plan.get('free')) or getattr(self,'avoid_mode','NOMINAL')!='NOMINAL': return None
        if self.edge.get('relaxed') or self.scheduler.state not in ('MOVING_SEGMENT','MOVING_TO_EXIT','APPROACHING_TURN','TURNING'): return None
        rest=self.remaining_path(p[:2])
        # Nearest point on the current leg; the robot is predicted to keep its
        # present sideways offset from the path (the whole path is shifted by it).
        best=None
        for k,(a,b) in enumerate(zip(rest,rest[1:])):
            dx,dy=b[0]-a[0],b[1]-a[1]; l2=dx*dx+dy*dy
            t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/l2)) if l2 else 0.
            foot=(a[0]+t*dx,a[1]+t*dy); d=math.dist(p[:2],foot)
            if best is None or d<best[0]-1e-9: best=(d,k,foot)
            if k>=len(self.edge['path'])-2: break
        d,k,foot=best
        if d>.25: return None
        ox,oy=p[0]-foot[0],p[1]-foot[1]
        return [(p[0],p[1])]+[(q[0]+ox,q[1]+oy) for q in rest[k+1:]]
    def remaining_path(self,position):
        path=list(self.edge['path']) if self.edge else []
        for edge in self.route_plan['edges'][self.segment_index+1:]: path+=edge['path'][1:]
        return path
    def notify(self,kind,**meta):
        """Queue a spoken/displayed notice (agent bridge events + panel)."""
        from agent.event_watcher import MESSAGES,label_vi
        meta={k:(round(v,2) if isinstance(v,float) else v) for k,v in meta.items()}
        if getattr(self,'notices',None) is None: self.notices=deque(maxlen=50)
        # Do not repeat the same sentence every second while a situation flickers.
        # HUMAN_PASSING: the tracker may give a person a new id after an occlusion.
        cooldown={'HUMAN_BLOCKING':15.,'OBJECT_BLOCKING':15.,'THANKS_HUMAN':10.,'THANKS_OBJECT':10.,'PATH_BLOCKED':30.,'BYPASS_STARTED':10.,'HUMAN_PASSING':12.}.get(kind,0.)
        said=getattr(self,'said',None)
        if said is None: said=self.said={}
        if cooldown and self.sim_time-said.get(kind,-1e9)<cooldown: return
        said[kind]=self.sim_time
        text=MESSAGES[kind].format(label=label_vi(meta.get('label')),distance=meta.get('distance',0.),target=self.destination or 'đích',reason=getattr(self,'reason',''))
        self.notices.append({'kind':kind,'message':text,'metadata':meta,'sim_time':self.sim_time})
        self.last_notice=text
        if hasattr(self.runtime,'status_message'): self.runtime.status_message='🗣 '+text
        if hasattr(self,'log') and self.log:
            try: self.log.write(json.dumps({'notice':{'kind':kind,'message':text,'sim_time':self.sim_time,**meta}},ensure_ascii=False)+'\n')
            except Exception: pass
    def behavior_step(self,state,position,velocity):
        """Decide what to do about people/objects on the remaining path.
        Returns True when the robot must stand still this cycle.
          person passed closely -> greet + ask them to stand still (HUMAN_PASSING)
          blocker, way round    -> take the detour (objects: BYPASS_STARTED)
          blocker, no way round -> stop at a polite distance and ask
                                   (person: HUMAN_BLOCKING, object: OBJECT_BLOCKING)
          blocker gone          -> thank them and continue"""
        if not self.edge or not self.route_plan or not hasattr(self,'greeted'): return False
        # The ESCAPE leg is the robot backing out of a tight spot (wall or a person
        # right next to it): let it move away instead of re-detecting that person.
        if self.edge.get('relaxed'): return False
        cfg=self.behavior_cfg; now=self.sim_time; radius=self.grid.map.radius
        obstacles=self.detector.obstacles; path=self.remaining_path(position)
        look=cfg.get('lookahead_m',4.5)
        found=obstacle_in_path(position,path,obstacles,radius+.05,look)
        blocking=found[0].get('id') if found else None
        passing=[(o,g) for o,g in near_path(position,path,obstacles,radius+cfg.get('human_pass_clearance_m',.75)+.35,min(look,3.5)) if o.get('id')!=blocking]
        for o,gap in passing:
            if o.get('id') not in self.greeted and gap<=2.5:
                self.greeted[o.get('id')]=now; self.notify('HUMAN_PASSING',label=o.get('label'),distance=gap)
                if self.behavior.get('state') is None: self.behavior={'state':'PASSING_HUMAN','target':o.get('id'),'label':o.get('label')}
        state_now=self.behavior.get('state')
        def passed_target():
            # Thank only once the greeted person is really behind us (no longer
            # beside the path ahead) and not in the same breath as the greeting.
            target=self.behavior.get('target')
            return all(o.get('id')!=target for o,_ in passing) and now-self.greeted.get(target,now)>=3.
        if found is None:
            waited=now-self.behavior.get('since',now)
            if state_now=='YIELD_HUMAN' and waited>=2.: self.notify('THANKS_HUMAN')
            elif state_now=='OBJECT_BLOCKED' and waited>=2.: self.notify('THANKS_OBJECT')
            elif state_now=='PASSING_HUMAN' and passed_target(): self.notify('THANKS_HUMAN')
            elif state_now=='BYPASS_OBJECT' and all(o.get('id')!=self.behavior.get('target') for o in obstacles if o.get('distance_m',9)<1.5): pass
            if state_now in ('YIELD_HUMAN','OBJECT_BLOCKED') or (state_now=='PASSING_HUMAN' and passed_target()):
                self.behavior={'state':None}
            self.yielding_to=None; return False
        o,gap=found; human=o['kind']=='human'
        if self.route_plan.get('free') and now-self.detour_tried.get(o.get('id'),-1e9)>=cfg.get('retry_seconds',1.):
            self.detour_tried[o.get('id')]=now
            if self.try_detour(state,position,path):
                if not human: self.notify('BYPASS_STARTED',label=o.get('label'))
                self.behavior={'state':'PASSING_HUMAN' if human else 'BYPASS_OBJECT','target':o.get('id'),'label':o.get('label')}
                if human and o.get('id') not in self.greeted:
                    self.greeted[o.get('id')]=now; self.notify('HUMAN_PASSING',label=o.get('label'),distance=gap)
                self.yielding_to=None; return False
        holding=state_now in ('YIELD_HUMAN','OBJECT_BLOCKED')
        stop=self.config['safety'].get('human_yield_distance_m',1.5) if human else cfg.get('object_stop_distance_m',1.2)
        limit=stop+self.safety.stop_distance(math.hypot(*velocity))+(.15 if holding else 0.)
        if gap>limit: return False
        if not human and state_now!='OBJECT_BLOCKED': self.notify('OBJECT_BLOCKING',label=o.get('label'),distance=gap)
        if human and state_now!='YIELD_HUMAN': self.notify('HUMAN_BLOCKING',label=o.get('label'),distance=gap)
        new_state='YIELD_HUMAN' if human else 'OBJECT_BLOCKED'
        self.behavior={'state':new_state,'target':o.get('id'),'label':o.get('label'),'distance':gap,
                       'since':self.behavior.get('since',now) if state_now==new_state else now}
        self.yielding_to=o.get('id') if human else None
        self.wait(f"Human near: person in path {gap:.1f} m ahead, asking to make way" if human
                  else f"Object blocking: {o.get('label','object')} in path {gap:.1f} m ahead, asking for help")
        return True
    def try_detour(self,state,position,path):
        """Adopt a new free plan that keeps clear of every blocker, if it is not
        much longer than the remaining trip."""
        cfg=self.behavior_cfg; plan=self.route_plan
        try: new=self.plan_goal(position,plan['goal'],plan['goal_yaw'],plan['label'],allow_fixed=False)
        except (NoValidPath,ValueError): return False
        if new.get('through_obstacles'): return False
        if obstacle_in_path(position,new['path'],self.detector.obstacles,self.grid.map.radius+.05,cfg.get('lookahead_m',4.5)): return False
        remaining=path_length([tuple(position)]+[tuple(q) for q in path[1:]])
        if new['length_m']>min(remaining*cfg.get('max_detour_ratio',1.8),remaining+cfg.get('max_detour_extra_m',8.)): return False
        blocker=obstacle_in_path(position,path,self.detector.obstacles,self.grid.map.radius+.05,cfg.get('lookahead_m',4.5))
        if blocker: self.detour_target=blocker[0].get('id')
        self.adopt_plan(state,new); return True
    def rejoin_lane_after_detour(self,state,p):
        """After walking round a person/object (the detour plan avoids the
        keep-right lane near it), plan again once it is behind the robot so the
        rest of the trip is back on the right-hand lane."""
        target=getattr(self,'detour_target',None)
        if target is None or not (self.route_plan and self.route_plan.get('free')): return False
        o=next((o for o in self.detector.obstacles if o.get('id')==target),None)
        if o is not None:
            c=[(o['bounds'][0][k]+o['bounds'][1][k])/2 for k in (0,1)]
            ahead=(c[0]-p[0])*math.cos(p[2])+(c[1]-p[1])*math.sin(p[2])
            if ahead>-.5 or box_distance(p[:2],o['bounds'])<1.5: return False
        self.detour_target=None
        try: self.replan_free(state)
        except (NoValidPath,ValueError): return False
        self.reason='Passed the blocker: back to the right-hand lane'
        return False
    def perception_summary(self):
        x,y,yaw=pose(self.runtime.last_state); rows=[]
        for o in self.detector.obstacles:
            c=[(o['bounds'][0][i]+o['bounds'][1][i])/2 for i in (0,1)]
            bearing=math.degrees(wrap(math.atan2(c[1]-y,c[0]-x)-yaw))
            rows.append({'kind':o.get('kind'),'label':o.get('label'),'distance_m':round(math.dist((x,y),c),2),
                         'bearing_deg':round(bearing),'source':o.get('source','ground truth')})
        return sorted(rows,key=lambda r:r['distance_m'])
    def monitor_grid(self,position):
        """Grid for the per-cycle monitor. The ESCAPE leg and a robot standing
        still in a tight spot (e.g. driven there manually, then a command is
        sent) use the relaxed body+pose-error footprint, so it is not faulted
        before it can walk out; everything else uses the full footprint."""
        edge=getattr(self,'edge',None)
        if edge and edge.get('relaxed'): return edge['grid']
        if (self.scheduler.state in ('IDLE','STOPPED','ARRIVED','PAUSED') and getattr(getattr(self.grid,'map',None),'free_space',None) is not None
                and not self.grid.map.safe(position)):
            from navigation.free_space import FreeSpaceLeg
            return FreeSpaceLeg(self.grid,relaxed=True)
        return self.grid
    def arrival_yaw(self,route,node):
        """Final yaw: a semantic trip may end on a connector leg, so use the
        heading configured for the destination node itself when there is one."""
        if self.destination:
            value=self.route_manager.arrival_heading(node)
            return value if value is not None else route.get('arrival_heading_rad')
        return route.get('arrival_heading_rad',0.)
    def location_for_node(self,node):
        locations=getattr(self,'location_registry',None) or Locations(ROOT/'configs/semantic_locations.json',self.route_manager.data['nodes'])
        return next((r['location_id'] for r in locations.names.values() if r['target_node']==node),node)
    def patrol_shortcut(self):
        """A single-room patrol goes straight to that room's door (free
        planning, or route graph when away from ENTRY)."""
        if self.route_mode=='alternate':
            raise ValueError('Alternate (round-robin) patrol starts at ENTRY; choose one room route or return to the elevator first')
        node=self.route_manager.data['routes'][self.selected_route()]['exit_node']
        return node,self.location_for_node(node)
    def fixed_grid(self):
        """Map without people (see RouteManager.edge); people are handled by
        yield_to_person and the safety supervisor while moving."""
        return getattr(self,'static_grid',None) or self.grid
    def yield_to_person(self,position,velocity):
        """Stop about human_yield_distance_m before a person standing on the
        remaining route and ask them to make way (HUMAN_BLOCKING event); go on
        by itself once the way is clear. Measured from the robot centre to the
        person; braking distance is added so it comes to rest at that gap."""
        path=list(self.edge['path'])
        for edge in self.route_plan['edges'][self.segment_index+1:]: path+=edge['path'][1:]
        distance=self.config['safety'].get('human_yield_distance_m',1.5)
        found=person_in_path(position,path,self.detector.obstacles,self.grid.map.radius,distance+1.5)
        limit=distance+self.safety.stop_distance(math.hypot(*velocity))+(.15 if self.yielding_to else 0.)
        if found is None or found[1]>limit:
            self.yielding_to=None; return False
        self.yielding_to=found[0].get('id')
        self.wait(f'Human near: person in path {found[1]:.1f} m ahead, asking to make way')
        return True
    def snapshot(self):
        value=super().snapshot()
        if not hasattr(self,'route_manager'): return value
        rid=self.active_route or self.selected_route(); status=dict(self.route_manager.status.get(rid,{'status':'UNVALIDATED'}))
        if status.get('length_m'):
            speed=min(self.config['local']['max_speed_m_s'],self.route_manager.data['routes'][rid]['speed_limit_m_s'])
            status['estimated_travel_seconds']=status['length_m']/speed
        if getattr(self,'destination',None):
            value.update(navigation_mode='SEMANTIC',semantic_path=self.route_plan['waypoints'] if self.route_plan else [],remaining_waypoints=self.route_plan['waypoints'][self.segment_index+1:] if self.route_plan else [])
        value.update(destination=getattr(self,'destination',None),saved_patrol=getattr(self,'saved_patrol',None),yielding_to=getattr(self,'yielding_to',None),
                     behavior_state=getattr(self,'behavior',{}).get('state'),planning='free' if getattr(self,'free_planning',False) else 'routes',
                     local_avoidance=getattr(self,'avoid_mode','NOMINAL'),
                     perceived=self.perception_summary() if hasattr(self,'detector') else [])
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
    def stop(self,reason='STOP PATROL'):
        self.deferred_request=None
        super().stop(reason)
    def manual_guard(self,cmd):
        """MANUAL driving keeps the operator's speed but brakes automatically:
        the translation is scaled so the robot can stop before a wall, an
        object, or a person (+social margin) in its direction of travel.
        Turning on the spot is never limited. Returns (command, blocked)."""
        v=math.hypot(cmd[0],cmd[1])
        if v<1e-3 or getattr(getattr(self,'grid',None),'map',None) is None: return cmd,False
        x,y,yaw=pose(self.runtime.last_state)
        dx=(math.cos(yaw)*cmd[0]-math.sin(yaw)*cmd[1])/v; dy=(math.sin(yaw)*cmd[0]+math.cos(yaw)*cmd[1])/v
        base=self.grid.map; extra=self.config['safety'].get('human_extra_m',.3)
        humans=[o for o in base.obstacles if o.get('kind')=='human']
        def clear(q,margin=0.):
            if not base.safe(q,margin): return False
            return all(box_distance(q,o['bounds'])>base.radius+extra for o in humans)
        def room(q):
            fs=base.free_space; c=fs.clearance(q) if fs is not None else 9.
            for o in base.obstacles: c=min(c,box_distance(q,o['bounds'])-(extra if o.get('kind')=='human' else 0.))
            return c
        if not clear((x,y)):
            # Already close (e.g. parked next to a wall): only moves that open up room.
            ok=room((x+dx*.1,y+dy*.1))>room((x,y))+.01
            return ([cmd[0]*min(1.,.2/v),cmd[1]*min(1.,.2/v),cmd[2]] if ok else [0.,0.,cmd[2]]),not ok
        reach=self.safety.stop_distance(v)+.15
        s=.05; free=None
        while s<=reach+1e-9:
            if not clear((x+dx*s,y+dy*s)): free=s; break
            s+=.05
        if free is None: return cmd,False
        lo,hi=0.,v
        for _ in range(12):
            mid=(lo+hi)/2
            if self.safety.stop_distance(mid)+.15<=free: lo=mid
            else: hi=mid
        if lo<.1: return [0.,0.,cmd[2]],True
        return [cmd[0]*lo/v,cmd[1]*lo/v,cmd[2]],True
    def on_robot_reset(self):
        self.deferred_request=None; self.detour_target=None
        self.pending_destination=None; self.destination=None; self.saved_patrol=None; self.restoring=False
        self.edge=None; self.active_route=None; self.route_plan=None; self.path=[]; self.segment_index=0
        self.return_only=False; self.blocked_since=None; self.position_recovery=False; self.local.reset([]); self.velocity_history.clear(); self.yielding_to=None
        self.behavior={'state':None}; self.greeted={}; self.detour_tried={}
        self.avoid_mode='NOMINAL'; self.evade_cooldown=-1.; self.stuck_replans=0; self.human_near_since=None
        if hasattr(self.detector,'reset'): self.detector.reset()   # relocalised: old observations are void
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
        for rid in manager.data['routes']: manager.validate(self.grid,rid,self.fixed_grid())
        self.route_manager=manager; self.select_route(payload['route_mode'],payload['alternate_first']); self.scheduler=RouteScheduler(payload['schedule']); self.event_index=0
        self.config=config; self.local=LocalPlanner(config['local']); self.safety.config=config['safety']
