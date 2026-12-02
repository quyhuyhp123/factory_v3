"""Constrain the existing grid/A* to one mandatory graph edge at a time."""
import math
from navigation.global_planner import NoValidPath
from navigation.local_planner import wrap
from navigation.lane_map import segment_distance
class CorridorGrid:
    def __init__(self,base,a,b,allowance,start=None):
        self.base=base; self.map=base.map; self.a=a; self.b=b; self.allowance=allowance
        self.start=tuple(start) if start is not None else None
        self.start_cell=base.world_to_cell(self.start) if self.start is not None else None
    def __getattr__(self,name): return getattr(self.base,name)
    def contains(self,p): return segment_distance(p,self.a,self.b)<=self.allowance
    def cell_to_world(self,c): return self.start if c==self.start_cell else self.base.cell_to_world(c)
    def free(self,c):
        if c==self.start_cell: return self.map.safe(self.start) and self.contains(self.start)
        return self.base.free(c) and self.contains(self.base.cell_to_world(c))
    def point_free(self,p):
        if self.start is not None and math.dist(p,self.start)<1e-8: return self.map.safe(p) and self.contains(p)
        return self.base.point_free(p) and self.contains(p) and self.free(self.world_to_cell(p))
    def segment_free(self,a,b):
        # Exact full-radius checks avoid falsely rejecting a safe actual robot
        # pose merely because the *rest* of its occupancy cell is unsafe.
        n=max(1,math.ceil(math.dist(a,b)/(self.base.resolution/3)))
        for i in range(n+1):
            p=(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)
            if not self.contains(p) or not self.map.safe(p): return False
        return True
def heading(a,b): return math.atan2(b[1]-a[1],b[0]-a[0])
def is_corner(a,b,c): return abs(wrap(heading(b,c)-heading(a,b)))>.5

class DirectedRouteGraph:
    """Directed patrol segments, retaining the verified route and edge index."""
    def __init__(self, manager):
        self.manager = manager
        self.nodes = manager.data['nodes']
        self.links = {node: {} for node in self.nodes}
        # Forward patrol legs plus door -> elevator return legs.
        for rid, route in manager.all_routes().items():
            for index, (a,b) in enumerate(zip(route['ordered_nodes'], route['ordered_nodes'][1:])):
                self.links[a].setdefault(b, (rid,index))

    def find_nearest_node(self, current_position: tuple) -> str:
        """Return the geometrically nearest node for diagnostics."""
        if len(current_position)!=2 or not all(map(math.isfinite,current_position)):
            raise ValueError('Invalid localization')
        return min(self.nodes,key=lambda n: math.dist(self.nodes[n],current_position))

    def find_shortest_path(self, start_node: str, target_node: str) -> list:
        """Dijkstra using world-space segment lengths in meters."""
        import heapq
        if start_node not in self.nodes or target_node not in self.nodes:
            raise ValueError('Unknown graph node')
        queue=[(0.,[start_node])]
        visited=set()
        while queue:
            cost,path=heapq.heappop(queue)
            a=path[-1]
            if a==target_node: return path
            if a in visited: continue
            visited.add(a)
            for b in self.links[a]:
                if b not in visited:
                    # 1 mm per leg: among equal lengths (collinear doors on the
                    # north corridor) prefer the plan with fewer waypoints.
                    heapq.heappush(queue,(cost+math.dist(self.nodes[a],self.nodes[b])+1e-3,path+[b]))
        raise NoValidPath('Unreachable directed destination')

    def plan_path_to_target(self, current_position: tuple, target_node: str, grid, fallback=None) -> dict:
        """Validate every leg with the patrol corridor planner before takeover.
        On a corridor the trip starts on the leg the robot stands on; off the
        corridors (e.g. after manual driving) a REJOIN leg first walks to the
        nearest corridor point within rejoin.max_distance_m."""
        from itertools import pairwise
        current_position=tuple(current_position)
        nearest=self.find_nearest_node(current_position)
        if target_node not in self.nodes: raise ValueError('Unknown destination')
        tight=not grid.map.safe(current_position)
        if tight:
            # The robot physically stands here but its full safety footprint
            # touches something; only a short ESCAPE leg (scanned map) may help.
            from navigation.free_space import RelaxedMap
            # 10 cm spare: the first gait steps drift ~6 cm before the walk-out starts.
            if getattr(grid.map,'free_space',None) is None or not RelaxedMap(grid.map).safe(current_position,.10):
                raise ValueError('Unsafe localization: robot body is within 10 cm of a wall/obstacle; drive it clear manually first')
        if nearest==target_node and math.dist(current_position,self.nodes[nearest])<1e-5:
            return dict(edges=[],waypoints=[nearest],points=[current_position],path=[current_position],length_m=0.,refs=[])
        best=None; best_near=None
        def consider(plan,near):
            nonlocal best,best_near
            # Doors 2-4 lie on the DOOR_5 -> NORTH corridor, so equal-length
            # candidates exist; prefer the leg that starts at the nearest
            # node so waypoints/logs name where the robot really is.
            if (best is None or plan['length_m']<best['length_m']-.05 or
                    (abs(plan['length_m']-best['length_m'])<=.05 and near<best_near)):
                best,best_near=plan,near
        on_corridor=False
        for a,neighbors in ({} if tight else self.links).items():
            if math.dist(current_position,self.nodes[nearest])<1e-5 and a!=nearest: continue
            for b in neighbors:
                if segment_distance(current_position,self.nodes[a],self.nodes[b])>self.manager.data['corridor_center_allowance_m']: continue
                on_corridor=True
                try:
                    nodes=[a]+self.find_shortest_path(b,target_node)
                    refs=[self.links[x][y] for x,y in pairwise(nodes)]
                    edges=[self.manager.edge(grid,r,i,current_position if j==0 else None,fallback) for j,(r,i) in enumerate(refs)]
                except NoValidPath:
                    continue
                path=[current_position]+[p for e in edges for p in e['path'][1:]]
                consider(dict(edges=edges,waypoints=nodes,points=[self.nodes[n] for n in nodes],path=path,
                              length_m=sum(math.dist(x,y) for x,y in pairwise(path)),refs=refs),math.dist(current_position,self.nodes[a]))
        if best is None and not on_corridor and self.manager.data.get('rejoin'):
            if getattr(grid.map,'free_space',None) is not None: best=self._rejoin_scanned(current_position,target_node,grid,fallback,tight)
            else: best=self._rejoin(current_position,target_node,grid,fallback)
        if best is None: raise NoValidPath('No verified approach to destination' if on_corridor or not self.manager.data.get('rejoin')
                                           else f"Robot is off the route corridors and no safe way back within {self.manager.data['rejoin']['max_distance_m']:.1f} m")
        return best

    def _rejoin_scanned(self, current, target_node, grid, fallback, tight):
        """Off the corridors with a scanned map: one Dijkstra flood over the
        free floor from the robot, then the cheapest corridor join point
        (walk there + corridor legs to the target). Optional ESCAPE leg first."""
        from itertools import pairwise
        from navigation.route_manager import REJOIN,ESCAPE
        from navigation.free_space import planner_for
        planner=planner_for(grid.map)
        refs0=[]; start=current
        if tight:
            clear=planner.escape_point(current)
            if clear is None: raise NoValidPath('ESCAPE: no clear way out of the tight spot')
            refs0=[(ESCAPE,(current,clear))]; start=clear
        try: flood=planner.flood(start)
        except NoValidPath: return None
        limit=self.manager.data['rejoin']['max_distance_m']; tails={}
        def tail(b):
            if b not in tails:
                try:
                    nodes=self.find_shortest_path(b,target_node)
                    tails[b]=(nodes,sum(math.dist(self.nodes[x],self.nodes[y]) for x,y in pairwise(nodes)))
                except NoValidPath: tails[b]=None
            return tails[b]
        candidates=[]
        for a,neighbors in self.links.items():
            for b in neighbors:
                rest=tail(b)
                if rest is None: continue
                pa,pb=self.nodes[a],self.nodes[b]; length=math.dist(pa,pb)
                for k in range(max(1,math.ceil(length/.25))+1):
                    q=(pa[0]+(pb[0]-pa[0])*k*.25/length,pa[1]+(pb[1]-pa[1])*k*.25/length) if k*.25<length else pb
                    if math.dist(q,pb)<.3: break
                    walk=planner.cost_to(flood,q)
                    if walk>limit: continue
                    candidates.append((walk+math.dist(q,pb)+rest[1],a,b,q))
        for _,a,b,q in sorted(candidates)[:12]:
            try:
                nodes=[a]+tail(b)[0]
                refs=refs0+[(REJOIN,(start,q))]+[self.links[x][y] for x,y in pairwise(nodes)]
                edges=[]
                if refs0: edges.append(self.manager.edge(grid,ESCAPE,refs0[0][1],current,fallback))
                edges.append(self.manager.edge(grid,REJOIN,(start,q),start,fallback))
                legs=refs[len(refs0)+1:]
                edges+=[self.manager.edge(grid,r,i,q if j==0 else None,fallback) for j,(r,i) in enumerate(legs)]
            except NoValidPath:
                continue
            path=[current]+[p for e in edges for p in e['path'][1:]]
            head=['CURRENT','CLEAR'] if refs0 else ['CURRENT']
            points=[current,start] if refs0 else [current]
            return dict(edges=edges,waypoints=head+['JOIN']+nodes[1:],points=points+[q]+[self.nodes[n] for n in nodes[1:]],
                        path=path,length_m=sum(math.dist(x,y) for x,y in pairwise(path)),refs=refs)
        return None

    def _rejoin(self, current, target_node, grid, fallback):
        from itertools import pairwise
        from navigation.route_manager import REJOIN
        limit=self.manager.data['rejoin']['max_distance_m']; best=None
        for a,neighbors in self.links.items():
            for b in neighbors:
                pa,pb=self.nodes[a],self.nodes[b]
                dx,dy=pb[0]-pa[0],pb[1]-pa[1]; length2=dx*dx+dy*dy
                t=max(0.,min(1.,((current[0]-pa[0])*dx+(current[1]-pa[1])*dy)/length2))
                q=(pa[0]+t*dx,pa[1]+t*dy)
                # A join at b itself is covered by the legs leaving b.
                if math.dist(current,q)>limit or math.dist(q,pb)<.3: continue
                try:
                    nodes=[a]+self.find_shortest_path(b,target_node)
                    refs=[(REJOIN,(current,q))]+[self.links[x][y] for x,y in pairwise(nodes)]
                    edges=[self.manager.edge(grid,REJOIN,(current,q),current,fallback)]
                    edges+=[self.manager.edge(grid,r,i,q if j==0 else None,fallback) for j,(r,i) in enumerate(refs[1:])]
                except NoValidPath:
                    continue
                path=[current]+[p for e in edges for p in e['path'][1:]]
                length=sum(math.dist(x,y) for x,y in pairwise(path))
                if best is None or length<best['length_m']-1e-6:
                    best=dict(edges=edges,waypoints=['CURRENT','JOIN']+nodes[1:],points=[current,q]+[self.nodes[n] for n in nodes[1:]],
                              path=path,length_m=length,refs=refs)
        return best
