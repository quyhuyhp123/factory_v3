"""Ordered route graph; no fallback straight lines or alternate-branch shortcuts."""
import json,math
from pathlib import Path
from navigation.route_graph import CorridorGrid
from navigation.global_planner import GlobalPlanner,NoValidPath
from navigation.speed_profile import load_speed_profile
ROOT=Path(__file__).resolve().parents[1]
REJOIN='REJOIN'  # pseudo route: off-corridor pose -> nearest corridor point
ESCAPE='ESCAPE'  # pseudo route: tight spot -> first pose with the full footprint clear
class RouteManager:
    def __init__(self,factory_config,data=None):
        self.data=data if data is not None else json.loads((ROOT/'configs/patrol_routes.json').read_text())
        if self.data['factory_id']!='v2' or self.data['source_factory_sha256']!=factory_config['source_factory_sha256']:
            raise ValueError('Route factory identity/hash mismatch')
        if self.data.get('version')!=1 or self.data['factory_usd']!=factory_config['factory_usd']: raise ValueError('Route schema/factory path mismatch')
        if not 0<self.data['corridor_center_allowance_m']<=.5: raise ValueError('Invalid route corridor allowance')
        if not self.data['routes']: raise ValueError('Empty route selection')
        for point in self.data['nodes'].values():
            if len(point)!=2 or not all(math.isfinite(v) for v in point): raise ValueError('Invalid route coordinates')
        common=self.data['common_nodes']
        returns=self.data.get('return_routes',{})
        connectors=self.data.get('connector_routes',{})
        if set(returns)&set(self.data['routes']): raise ValueError('Return route ID clashes with a patrol route')
        if set(connectors)&(set(returns)|set(self.data['routes'])) or REJOIN in self.all_routes(): raise ValueError('Connector route ID clashes')
        exits={r['exit_node'] for r in self.data['routes'].values()}
        for rid,route in [*self.data['routes'].items(),*returns.items(),*connectors.items()]:
            nodes=route['ordered_nodes']
            if any(n not in self.data['nodes'] for n in nodes): raise ValueError('Unknown route graph node')
            if any(math.dist(self.data['nodes'][a],self.data['nodes'][b])<1e-4 for a,b in zip(nodes,nodes[1:])): raise ValueError('Degenerate route edge')
            if rid in connectors: pass  # plain corridor links between neighbouring nodes
            elif rid in returns:
                # Door -> elevator: start at a patrol exit, then the common
                # checkpoints in reverse, ending at ENTRY.
                if nodes[0] not in exits or nodes[1:]!=common[::-1] or nodes[-1]!=route['exit_node']:
                    raise ValueError('Return route must run from a room door back through the common checkpoints to ENTRY')
            elif nodes[:len(common)]!=common or nodes[-1]!=route['exit_node']:
                raise ValueError('Missing mandatory route checkpoints')
            if route['mandatory_segments']!=[a+'__'+b for a,b in zip(nodes,nodes[1:])]: raise ValueError('Route segment ID/order mismatch')
            if not .12<=route['speed_limit_m_s']<=load_speed_profile()['maximum_verified_m_s'] or not 0<route['turn_speed_limit_rad_s']<=1. or not .08<=route['waypoint_tolerance_m']<=.2:
                raise ValueError('Invalid route velocity/tolerance')
            if any(k not in nodes or not math.isfinite(v) for k,v in route.get('heading_at_turns_rad',{}).items()): raise ValueError('Invalid optional turn heading')
        rejoin=self.data.get('rejoin')
        if rejoin is not None and not (0<rejoin['max_distance_m']<=200 and 0<rejoin['corridor_m']<=1.5 and
                .12<=rejoin['speed_limit_m_s']<=load_speed_profile()['maximum_verified_m_s'] and 0<rejoin['turn_speed_limit_rad_s']<=1. and .08<=rejoin['waypoint_tolerance_m']<=.2):
            raise ValueError('Invalid rejoin settings')
        self.status={}; self.plans={}
    def route_id(self,mode,completed=0,first=None):
        if mode=='alternate':
            # Round-robin over every configured route, starting at `first`.
            ids=list(self.data['routes'])
            first=ids[0] if first is None else first
            if first not in ids: raise ValueError('Unknown first alternate route')
            return ids[(ids.index(first)+completed)%len(ids)]
        if mode not in self.data['routes']: raise ValueError('Unknown route')
        return mode
    def route(self,route_id):
        """Patrol, return, connector or the REJOIN pseudo-route profile by ID."""
        if route_id in (REJOIN,ESCAPE,'FREE'):
            r=self.data.get('rejoin') or {'speed_limit_m_s':.22,'turn_speed_limit_rad_s':.5,'waypoint_tolerance_m':.13}
            # FREE legs follow the operator's speed (panel); ESCAPE stays slow.
            return {'route_id':route_id,'speed_limit_m_s':.12 if route_id==ESCAPE else (1. if route_id=='FREE' else r['speed_limit_m_s']),'turn_speed_limit_rad_s':r['turn_speed_limit_rad_s'],
                    'waypoint_tolerance_m':r['waypoint_tolerance_m'],'heading_at_turns_rad':{}}
        return self.all_routes()[route_id]
    def all_routes(self):
        """Patrol legs, door -> elevator returns, then corridor connectors."""
        return {**self.data['routes'],**self.data.get('return_routes',{}),**self.data.get('connector_routes',{})}
    def arrival_heading(self,node):
        """Arrival yaw configured for a destination node (first route ending there)."""
        for route in self.all_routes().values():
            if route.get('exit_node')==node and 'arrival_heading_rad' in route: return route['arrival_heading_rad']
        return None
    def edge(self,grid,route_id,index,start=None,fallback=None):
        """Plan one leg. People are not fixed geometry: when they leave no room
        to pass inside the corridor, `fallback` (the map without people) gives
        the nominal leg; the robot then walks it and stops before the person
        (MultiRouteController human yield), like a real robot that only sees
        people once it gets close."""
        try: return self._edge(grid,route_id,index,start)
        except NoValidPath:
            if fallback is None or fallback is grid: raise
            return self._edge(fallback,route_id,index,start)
    def _edge(self,grid,route_id,index,start=None):
        if route_id==ESCAPE:
            from navigation.free_space import FreeSpaceLeg
            a,b=index; leg=FreeSpaceLeg(grid,relaxed=True); s=tuple(start or a)
            if not leg.segment_free(s,b): raise NoValidPath('ESCAPE: no clear way out of the tight spot')
            return {'id':'ESCAPE','start_node':'CURRENT','end_node':'CLEAR','path':[s,tuple(b)],'grid':leg,'goal':tuple(b),'relaxed':True}
        if route_id==REJOIN and getattr(grid.map,'free_space',None) is not None:
            # Scanned free floor: walk anywhere it is clear, not just near the corridor.
            from navigation.free_space import FreeSpaceLeg,planner_for
            a,b=index; planner=planner_for(grid.map)
            try: path=planner.path(planner.flood(tuple(start or a)),tuple(b))
            except NoValidPath as exc: raise NoValidPath('REJOIN: '+str(exc)) from exc
            return {'id':'REJOIN','start_node':'CURRENT','end_node':'JOIN','path':path,'grid':FreeSpaceLeg(grid),'goal':tuple(b)}
        if route_id==REJOIN:
            # index = (pose when the trip was planned, corridor join point).
            a,b=index; constrained=CorridorGrid(grid,a,b,self.data['rejoin']['corridor_m'],start)
            try: path=GlobalPlanner(constrained).plan(start or a,b)
            except NoValidPath as exc: raise NoValidPath('REJOIN: '+str(exc)) from exc
            return {'id':'REJOIN','start_node':'CURRENT','end_node':'JOIN','path':path,'grid':constrained,'goal':tuple(b)}
        route=self.route(route_id); nodes=route['ordered_nodes']; a=self.data['nodes'][nodes[index]]; b=self.data['nodes'][nodes[index+1]]
        constrained=CorridorGrid(grid,a,b,self.data['corridor_center_allowance_m'],start)
        try:
            planner=GlobalPlanner(constrained)
            if start is not None and math.dist(start,b)>.8:
                dx,dy=b[0]-a[0],b[1]-a[1]; length=math.hypot(dx,dy)
                t=max(0.,min(1.,((start[0]-a[0])*dx+(start[1]-a[1])*dy)/(length*length)+.6/length))
                anchor=(a[0]+t*dx,a[1]+t*dy)
                path=planner.plan(start,anchor)+planner.plan(anchor,b)[1:]
            else: path=planner.plan(start or a,b)
        except NoValidPath as exc: raise NoValidPath('INVALID_ROUTE_SEGMENT '+route['mandatory_segments'][index]+': '+str(exc)) from exc
        return {'id':route['mandatory_segments'][index],'start_node':nodes[index],'end_node':nodes[index+1],'path':path,'grid':constrained,'goal':b}
    def validate(self,grid,route_id,fallback=None):
        route=self.route(route_id); edges=[]
        try:
            for i in range(len(route['ordered_nodes'])-1): edges.append(self.edge(grid,route_id,i,fallback=fallback))
        except NoValidPath as exc:
            self.status[route_id]={'status':'INVALID_ROUTE_SEGMENT','error':str(exc)}; raise
        path=[edges[0]['path'][0]]+[p for e in edges for p in e['path'][1:]]
        plan={'route_id':route_id,'edges':edges,'path':path,'length_m':sum(math.dist(a,b) for a,b in zip(path,path[1:])),'waypoints':route['ordered_nodes']}
        self.plans[route_id]=plan; self.status[route_id]={'status':'VALID','length_m':plan['length_m'],'waypoints':len(plan['waypoints']),'estimated_travel_seconds':plan['length_m']/route['speed_limit_m_s'],'estimate_only':True}
        return plan
