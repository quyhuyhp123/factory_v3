"""Free trips: from wherever the robot stands to any goal pose, planned over the
scanned free floor plus the obstacles the sensors currently see.

No hand-drawn route is required. The verified corridors in the lane map stay
part of the allowed area, but the path is whatever the planner finds shortest
(with extra room kept around people and objects). Planning order:
  1. current obstacles inflated (people get social clearance)  -> preferred
  2. current obstacles, plain                                  -> tight squeeze
  3. static map only (perceived obstacles ignored)             -> the robot walks
     up to the blocker and the behaviour layer asks for help
A tight start spot first gets a short ESCAPE leg (see free_space.RelaxedMap).
The planner's polyline is then reshaped (navigation.corridor_lanes): keep-right
straight lanes in the corridors, and corners rounded into arcs walked without
stopping. Every reshaped segment is re-checked with the exact footprint.
"""
import json
import math
from itertools import pairwise
from pathlib import Path

from navigation.corridor_lanes import lanes_for,round_corners
from navigation.free_space import LiveLeg,planner_for,RelaxedMap
from navigation.global_planner import NoValidPath
from navigation.lane_map import LaneMap

FREE='FREE'
_TURNING=None


def turning_config():
    global _TURNING
    if _TURNING is None:
        cfg=Path(__file__).resolve().parents[1]/'configs/navigation.json'
        _TURNING=json.loads(cfg.read_text(encoding='utf-8-sig')).get('turning',{}) if cfg.exists() else {}
    return _TURNING


def inflate(lane_map,extra):
    """Same map with each perceived obstacle grown by extra[kind] metres."""
    if not extra or not lane_map.obstacles: return lane_map
    grown=[]
    for o in lane_map.obstacles:
        e=extra.get(o.get('kind'),0.)
        (x0,y0),(x1,y1)=o['bounds']
        grown.append(dict(o,bounds=[[x0-e,y0-e],[x1+e,y1+e]]))
    return LaneMap(lane_map.config,grown,lane_map.floor,lane_map.free_space)


def path_length(path): return sum(math.dist(a,b) for a,b in pairwise(path))


def plan_free_trip(grid,position,goal,goal_yaw=None,label='GOAL',extra=None,fixed=None,live=None,allow_fixed=True,speed=None,gait_gap=0.,escape_clearance=.10):
    """grid/fixed: OccupancyGrid-like (.map) with / without perceived obstacles.
    live: callable returning the controller's current grid, so edge safety
    checks always use the newest obstacle map. Returns the plan dict used by
    MultiRouteController (edges/waypoints/points/refs/path/length_m)."""
    position=tuple(position); goal=tuple(goal)
    live=live or (lambda: grid)
    lane=grid.map
    if lane.free_space is None: raise NoValidPath('Free trips need the scanned free-space map')
    refs=[]; edges=[]; points=[position]; names=['START']; start=position
    if not lane.safe(position):
        # escape_clearance: body clearance needed to back out automatically (10 cm; a
        # controller that sways/coasts more, SONIC, asks for the 5 cm physical limit).
        if not RelaxedMap(lane).safe(position,escape_clearance):
            raise ValueError(f'Unsafe localization: robot body is within {100*escape_clearance:.0f} cm of a wall/obstacle; drive it clear manually first')
        clear=planner_for(lane).escape_point(position)
        if clear is None: raise NoValidPath('ESCAPE: no clear way out of the tight spot')
        edges.append({'id':'ESCAPE','start_node':'START','end_node':'CLEAR','path':[position,clear],'grid':LiveLeg(live,relaxed=True),'goal':clear,'relaxed':True})
        refs.append(('ESCAPE',(position,clear))); points.append(clear); names.append('CLEAR'); start=clear
    maps=[inflate(lane,extra),lane]+([fixed.map] if allow_fixed and fixed is not None and fixed.map is not lane else [])
    if maps[0] is not lane and lane.safe(start) and not maps[0].safe(start):
        # Standing inside a person's/object's extra clearance: first step back out
        # of it (away from them), then plan around with the full clearance.
        out=planner_for(maps[0]).escape_point(start,reach=2.)
        if out is not None and math.dist(out,start)>.05:
            edges.append({'id':'STEP_BACK','start_node':names[-1],'end_node':'CLEAR','path':[start,out],'grid':LiveLeg(live),'goal':out})
            refs.append(('ESCAPE',(start,out))); points.append(out); names.append('CLEAR'); start=out
    path=None; error=None; used=None
    for k,m in enumerate(maps):
        if k and m is maps[k-1]: continue
        try:
            planner=planner_for(m); path=planner.path(planner.flood(start),goal); used=k; break
        except NoValidPath as exc: error=exc
    if path is None: raise NoValidPath(f'No free path to {label}: {error}')
    # Drop tiny hops (smoothing can leave a few centimetres next to start/goal).
    clean=[path[0]]
    for p in path[1:-1]:
        if math.dist(p,clean[-1])>=.05: clean.append(p)
    if math.dist(path[-1],clean[-1])<.05 and len(clean)>1: clean[-1]=path[-1]
    else: clean.append(path[-1])
    meta=[{} for _ in clean[1:]]
    check=planner_for(maps[used]).exact_segment
    lanes=lanes_for(lane)
    if lanes is not None: clean,meta=lanes.for_speed(speed,gait_gap).apply(clean,check)
    turning=turning_config()
    if turning: clean,meta=round_corners(clean,meta,check,turning)
    groups=[]                                   # consecutive arc segments -> one curved edge
    for i,(a,b) in enumerate(pairwise(clean)):
        if groups and meta[i].get('arc') and groups[-1][1].get('arc')==meta[i].get('arc') and groups[-1][2]: groups[-1][0].append(b)
        else: groups.append([[a,b],dict(meta[i]),bool(meta[i].get('arc'))])
    for i,(path_i,meta_i,_) in enumerate(groups):
        last=i==len(groups)-1; a,b=path_i[0],path_i[-1]
        edges.append({'id':f'FREE_{i+1}','start_node':names[-1],'end_node':label if last else f'W{i+1}','path':[tuple(q) for q in path_i],
                      'grid':LiveLeg(live),'goal':tuple(b),**{k:v for k,v in meta_i.items() if v is not None}})
        refs.append((FREE,(a,b))); points.append(b); names.append(label if last else f'W{i+1}')
    full=[position]+[p for e in edges for p in e['path'][1:]]
    return dict(free=True,edges=edges,waypoints=names,points=points,refs=refs,path=full,length_m=path_length(full),
                goal=goal,goal_yaw=goal_yaw,label=label,through_obstacles=used==len(maps)-1 and len(maps)>2)
