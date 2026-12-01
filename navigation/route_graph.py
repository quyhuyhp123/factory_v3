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
                    heapq.heappush(queue,(cost+math.dist(self.nodes[a],self.nodes[b]),path+[b]))
        raise NoValidPath('Unreachable directed destination')

    def plan_path_to_target(self, current_position: tuple, target_node: str, grid) -> dict:
        """Validate every leg with the patrol corridor planner before takeover."""
        from itertools import pairwise
        nearest=self.find_nearest_node(current_position)
        if target_node not in self.nodes or not grid.map.safe(current_position):
            raise ValueError('Unknown destination or unsafe localization')
        if nearest==target_node and math.dist(current_position,self.nodes[nearest])<1e-5:
            return dict(edges=[],waypoints=[nearest],path=[current_position],length_m=0.,refs=[])
        best=None
        for a,neighbors in self.links.items():
            if math.dist(current_position,self.nodes[nearest])<1e-5 and a!=nearest: continue
            for b in neighbors:
                if segment_distance(current_position,self.nodes[a],self.nodes[b])>self.manager.data['corridor_center_allowance_m']: continue
                try:
                    nodes=[a]+self.find_shortest_path(b,target_node)
                    refs=[self.links[x][y] for x,y in pairwise(nodes)]
                    edges=[self.manager.edge(grid,r,i,current_position if j==0 else None) for j,(r,i) in enumerate(refs)]
                except NoValidPath:
                    continue
                path=[current_position]+[p for e in edges for p in e['path'][1:]]
                length=sum(math.dist(x,y) for x,y in pairwise(path))
                # Doors 2-4 lie on the DOOR_5 -> NORTH corridor, so equal-length
                # candidates exist; prefer the leg that starts at the nearest
                # node so waypoints/logs name where the robot really is.
                near=math.dist(current_position,self.nodes[a])
                if (best is None or length<best['length_m']-.05 or
                        (abs(length-best['length_m'])<=.05 and near<best_near)):
                    best,best_near=dict(edges=edges,waypoints=nodes,path=path,length_m=length,refs=refs),near
        if best is None: raise NoValidPath('No verified approach to destination')
        return best
