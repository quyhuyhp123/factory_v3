"""Free-floor map 'scanned' from static scene geometry, and a planner over it.

The verified route corridors (configs/navigation_map_v2.json allowed_lanes)
only cover the circulation lanes. A robot that was driven or pushed elsewhere
(open floor, inside a room) still needs a safe way back. On the real robot that
map comes from a one-off lidar/SLAM scan; in simulation the MuJoCo static
geometry is rasterised once instead (walls, glass, furniture, doors), so the
planner never sees anything a scan would not.

FreeSpace.clear(p, r) is conservative: obstacles mark every cell they touch,
and the clearance subtracts a full cell diagonal for the query offset.
"""
import heapq
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from navigation.global_planner import NoValidPath


def _hull(points):
    pts=sorted(set(map(tuple,points)))
    if len(pts)<3: return pts
    def cross(o,a,b): return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower,upper=[],[]
    for p in pts:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0: lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0: upper.pop()
        upper.append(p)
    return lower[:-1]+upper[:-1]


def _inside_convex(xs,ys,hull):
    """Vectorised point-in-convex-polygon (counter-clockwise hull)."""
    mask=np.ones(xs.shape,dtype=bool)
    for a,b in zip(hull,hull[1:]+hull[:1]):
        mask&=(b[0]-a[0])*(ys-a[1])-(b[1]-a[1])*(xs-a[0])>=0
    return mask


class FreeSpace:
    def __init__(self,occupied,origin,resolution):
        self.occupied=occupied; self.origin=tuple(origin); self.resolution=float(resolution)
        self.height,self.width=occupied.shape
        # Distance (m) from each cell centre to the nearest occupied cell centre.
        self.distance=ndimage.distance_transform_edt(~occupied)*self.resolution
        self.bounds=[list(self.origin),[self.origin[0]+self.width*self.resolution,self.origin[1]+self.height*self.resolution]]

    @classmethod
    def from_boxes(cls,boxes,bounds,resolution=.04):
        """boxes: iterable of XY corner lists (any convex footprint)."""
        (x0,y0),(x1,y1)=bounds
        width=math.ceil((x1-x0)/resolution); height=math.ceil((y1-y0)/resolution)
        occupied=np.zeros((height,width),dtype=bool)
        half=resolution/2
        for corners in boxes:
            # Minkowski sum with one cell: every cell the footprint touches.
            hull=_hull([(x+dx,y+dy) for x,y in corners for dx in (-half,half) for dy in (-half,half)])
            xs=[p[0] for p in hull]; ys=[p[1] for p in hull]
            c0=max(0,math.floor((min(xs)-x0)/resolution)); c1=min(width,math.ceil((max(xs)-x0)/resolution)+1)
            r0=max(0,math.floor((min(ys)-y0)/resolution)); r1=min(height,math.ceil((max(ys)-y0)/resolution)+1)
            if c0>=c1 or r0>=r1: continue
            gx,gy=np.meshgrid(x0+(np.arange(c0,c1)+.5)*resolution,y0+(np.arange(r0,r1)+.5)*resolution)
            occupied[r0:r1,c0:c1]|=_inside_convex(gx,gy,hull)
        return cls(occupied,(x0,y0),resolution)

    @classmethod
    def from_mujoco(cls,model,data,z_range=(.06,1.9),resolution=.04,margin=.5):
        """Rasterise static (world-body) boxes/cylinders that overlap the
        robot's height band. Robot links and mocap test people are not part of
        the world body, so they are never baked into the map."""
        import mujoco
        boxes=[]; extents=[]
        for g in range(model.ngeom):
            if model.geom_bodyid[g]!=0: continue
            kind=model.geom_type[g]
            if kind not in (mujoco.mjtGeom.mjGEOM_BOX,mujoco.mjtGeom.mjGEOM_CYLINDER): continue
            R=data.geom_xmat[g].reshape(3,3); c=data.geom_xpos[g]; s=model.geom_size[g]
            half=s[:3] if kind==mujoco.mjtGeom.mjGEOM_BOX else np.array([s[0],s[0],s[1]])
            zh=float(np.abs(R[2])@half)
            if c[2]+zh<z_range[0] or c[2]-zh>z_range[1]: continue
            corners=[tuple((c+R@(half*np.array(sign)))[:2]) for sign in
                     [(i,j,k) for i in (-1,1) for j in (-1,1) for k in (-1,1)]]
            boxes.append(corners); extents+=corners
        if not boxes: return None
        xs=[p[0] for p in extents]; ys=[p[1] for p in extents]
        bounds=[(min(xs)-margin,min(ys)-margin),(max(xs)+margin,max(ys)+margin)]
        return cls.from_boxes(boxes,bounds,resolution)

    def cell(self,p):
        return math.floor((p[1]-self.origin[1])/self.resolution),math.floor((p[0]-self.origin[0])/self.resolution)

    def clearance(self,p):
        r,c=self.cell(p)
        if not (0<=r<self.height and 0<=c<self.width): return 0.
        return max(0.,self.distance[r,c]-math.sqrt(2)*self.resolution)

    def clear(self,p,radius): return self.clearance(p)>=radius

    def clear_mask(self,xs,ys,radius):
        r=np.floor((ys-self.origin[1])/self.resolution).astype(int); c=np.floor((xs-self.origin[0])/self.resolution).astype(int)
        ok=(r>=0)&(r<self.height)&(c>=0)&(c<self.width)
        out=np.zeros(xs.shape,dtype=bool)
        out[ok]=self.distance[r[ok],c[ok]]-math.sqrt(2)*self.resolution>=radius
        return out


def _segment_distance_mask(xs,ys,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; l2=dx*dx+dy*dy
    t=np.clip(((xs-a[0])*dx+(ys-a[1])*dy)/l2,0,1) if l2 else 0
    return np.hypot(xs-a[0]-t*dx,ys-a[1]-t*dy)


def _polygon_masks(xs,ys,polygon):
    inside=np.zeros(xs.shape,dtype=bool); edge=np.full(xs.shape,np.inf)
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if (a[1]!=b[1]):
            cross=((a[1]>ys)!=(b[1]>ys))&(xs<(b[0]-a[0])*(ys-a[1])/(b[1]-a[1])+a[0])
            inside^=cross
        edge=np.minimum(edge,_segment_distance_mask(xs,ys,a,b))
    return inside,edge


def safe_mask(lane_map,xs,ys,extra=0.):
    """Vectorised LaneMap.safe for many points (same rules, same margins)."""
    r=lane_map.radius+extra
    if lane_map.free_space is not None: ok=lane_map.free_space.clear_mask(xs,ys,r)  # scan is authoritative
    else:
        ok=np.zeros(xs.shape,dtype=bool)
        for poly in lane_map.lanes:
            inside,edge=_polygon_masks(xs,ys,poly); ok|=inside&(edge>=r)
    if lane_map.floor:
        lo,hi=lane_map.floor
        ok&=(xs-r>=lo[0])&(xs+r<=hi[0])&(ys-r>=lo[1])&(ys+r<=hi[1])
    for poly in lane_map.forbidden:
        inside,edge=_polygon_masks(xs,ys,poly); ok&=~inside&(edge>r)
    for o in lane_map.obstacles:
        (lx,ly),(hx,hy)=o['bounds']
        ok&=np.hypot(np.maximum(np.maximum(lx-xs,0),xs-hx),np.maximum(np.maximum(ly-ys,0),ys-hy))>r
    return ok


class FreeSpacePlanner:
    """Whole-floor planner on cells that are entirely safe (like OccupancyGrid,
    vectorised). One Dijkstra flood gives the walking distance from the robot
    to every cell, so all corridor join points are compared at once."""
    def __init__(self,lane_map,resolution=.1,preferred_extra=.12,narrow_cost=1.3):
        fs=lane_map.free_space
        if fs is None: raise NoValidPath('No scanned free-space map')
        self.map=lane_map; self.resolution=resolution
        xs=[p[0] for poly in lane_map.lanes for p in poly]+[fs.bounds[0][0],fs.bounds[1][0]]
        ys=[p[1] for poly in lane_map.lanes for p in poly]+[fs.bounds[0][1],fs.bounds[1][1]]
        self.origin=(min(xs),min(ys))
        self.width=math.ceil((max(xs)-self.origin[0])/resolution); self.height=math.ceil((max(ys)-self.origin[1])/resolution)
        gx,gy=np.meshgrid(self.origin[0]+(np.arange(self.width)+.5)*resolution,self.origin[1]+(np.arange(self.height)+.5)*resolution)
        self.free=safe_mask(lane_map,gx,gy,resolution*math.sqrt(2)/2)
        # Cells with extra clearance are preferred (cost x1, others x narrow_cost)
        # so paths keep to the middle of openings: gait sway and corner cutting
        # then stay inside the full footprint instead of tripping the monitor.
        self.preferred=self.free&safe_mask(lane_map,gx,gy,resolution*math.sqrt(2)/2+preferred_extra)
        index=-np.ones(self.free.shape,dtype=np.int64); cells=np.argwhere(self.free)
        index[self.free]=np.arange(len(cells)); self.index=index; self.cells=cells
        rows,cols,weights=[],[],[]
        H,W=self.free.shape; f=self.free
        for dr,dc in [(0,1),(1,0),(1,1),(1,-1)]:
            r_lo,r_hi=0,H-dr
            c_lo,c_hi=(0,W-dc) if dc>=0 else (-dc,W)
            both=f[r_lo:r_hi,c_lo:c_hi]&f[r_lo+dr:r_hi+dr,c_lo+dc:c_hi+dc]
            if dr and dc:  # no diagonal corner cutting
                both&=f[r_lo:r_hi,c_lo+dc:c_hi+dc]&f[r_lo+dr:r_hi+dr,c_lo:c_hi]
            rr,cc=np.nonzero(both); rr+=r_lo; cc+=c_lo
            wide=self.preferred[rr,cc]&self.preferred[rr+dr,cc+dc]
            rows.append(index[rr,cc]); cols.append(index[rr+dr,cc+dc]); weights.append(np.where(wide,1.,narrow_cost)*math.hypot(dr,dc)*resolution)
        rows=np.concatenate(rows); cols=np.concatenate(cols); weights=np.concatenate(weights)
        n=len(cells)
        self.graph=coo_matrix((np.concatenate([weights,weights]),(np.concatenate([rows,cols]),np.concatenate([cols,rows]))),shape=(n,n)).tocsr()

    def world_to_cell(self,p):
        return math.floor((p[1]-self.origin[1])/self.resolution),math.floor((p[0]-self.origin[0])/self.resolution)
    def cell_to_world(self,rc):
        return (self.origin[0]+(rc[1]+.5)*self.resolution,self.origin[1]+(rc[0]+.5)*self.resolution)

    def exact_segment(self,a,b,relaxed=False):
        m=RelaxedMap(self.map) if relaxed else self.map
        n=max(1,math.ceil(math.dist(a,b)/(self.resolution/3)))
        return all(m.safe((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))

    def escape_point(self,p,reach=1.5,spare=.15):
        """Nearest whole-safe cell reachable from p by a straight segment that
        stays clear for the relaxed (body-radius) footprint. It keeps `spare`
        metres beyond the full footprint, so stopping anywhere within the
        waypoint tolerance of it is already fully safe."""
        r0,c0=self.world_to_cell(p); k=math.ceil(reach/self.resolution)
        options=sorted((math.dist(p,self.cell_to_world((r,c))),(r,c)) for r in range(r0-k,r0+k+1) for c in range(c0-k,c0+k+1)
                       if 0<=r<self.height and 0<=c<self.width and self.free[r,c] and math.dist(p,self.cell_to_world((r,c)))<=reach)
        for _,cell in options[:400]:
            q=self.cell_to_world(cell)
            if self.map.safe(q,spare) and self.exact_segment(p,q,relaxed=True): return q
        return None

    def attach(self,p,reach=.45):
        """Free cell joined to an off-grid point by an exactly safe segment
        (relaxed footprint if p itself is only body-clear, e.g. ESCAPE end)."""
        relaxed=not self.map.safe(p)
        r0,c0=self.world_to_cell(p); best=None
        k=math.ceil(reach/self.resolution)
        for r in range(r0-k,r0+k+1):
            for c in range(c0-k,c0+k+1):
                if 0<=r<self.height and 0<=c<self.width and self.free[r,c]:
                    d=math.dist(p,self.cell_to_world((r,c)))
                    if d<=reach and (best is None or d<best[0]): best=(d,(r,c))
        if best and best[0]>1e-9 and not self.exact_segment(p,self.cell_to_world(best[1]),relaxed):
            # Try the others in distance order.
            options=sorted((math.dist(p,self.cell_to_world((r,c))),(r,c)) for r in range(r0-k,r0+k+1) for c in range(c0-k,c0+k+1)
                           if 0<=r<self.height and 0<=c<self.width and self.free[r,c] and math.dist(p,self.cell_to_world((r,c)))<=reach)
            best=next((o for o in options if self.exact_segment(p,self.cell_to_world(o[1]),relaxed)),None)
        return None if best is None else best[1]

    def flood(self,start):
        cell=self.attach(start)
        if cell is None: raise NoValidPath('FREE_SPACE: robot pose not connected to the scanned free floor')
        source=self.index[cell]
        distance,predecessors=dijkstra(self.graph,indices=source,return_predecessors=True)
        return dict(start=tuple(start),source=source,distance=distance,predecessors=predecessors,
                    offset=math.dist(start,self.cell_to_world(cell)))

    def cost_to(self,flood,p):
        r,c=self.world_to_cell(p)
        if not (0<=r<self.height and 0<=c<self.width) or not self.free[r,c]: return math.inf
        return flood['offset']+flood['distance'][self.index[r,c]]+math.dist(p,self.cell_to_world((r,c)))

    def path(self,flood,goal):
        cell=self.attach(goal)
        if cell is None or not math.isfinite(flood['distance'][self.index[cell]]): raise NoValidPath('FREE_SPACE: goal not reachable on the scanned floor')
        chain=[]; node=self.index[cell]
        while node>=0 and node!=flood['source']:
            chain.append(node); node=flood['predecessors'][node]
        chain.append(flood['source']); chain.reverse()
        points=[flood['start']]+[self.cell_to_world(tuple(self.cells[i])) for i in chain]+[tuple(goal)]
        return self.smooth(points)

    def cells_free(self,a,b,allowed=()):
        """Shortcut stays on preferred cells, or on narrow cells the grid path
        itself had to use (a doorway), never newly hugging a wall."""
        n=max(1,math.ceil(math.dist(a,b)/(self.resolution/3)))
        for i in range(n+1):
            r,c=self.world_to_cell((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n))
            if not (0<=r<self.height and 0<=c<self.width and self.free[r,c]): return False
            if not self.preferred[r,c] and (r,c) not in allowed: return False
        return True

    def smooth(self,points):
        """Shortcut grid steps. Interior hops stay on whole-safe cells; hops
        that touch the off-grid start/goal are checked exactly."""
        allowed={self.world_to_cell(p) for p in points[1:-1]}
        relaxed=not self.map.safe(points[0])
        def ok(i,j):
            if not self.cells_free(points[i],points[j],allowed) and not (j==i+1): return False
            if i==0: return self.exact_segment(points[i],points[j],relaxed)
            if j==len(points)-1: return self.exact_segment(points[i],points[j])
            return True
        out=[points[0]]; i=0
        while i<len(points)-1:
            j=i+1; best=j; misses=0
            while j<len(points):
                if ok(i,j): best=j; misses=0
                else:
                    misses+=1
                    if misses>8: break
                j+=1
            out.append(points[best]); i=best
        return out


def planner_for(lane_map):
    """Cache one planner per LaneMap (a new LaneMap is built when obstacles change)."""
    planner=getattr(lane_map,'_free_space_planner',None)
    if planner is None:
        planner=FreeSpacePlanner(lane_map); lane_map._free_space_planner=planner
    return planner


class RelaxedMap:
    """Body-radius footprint (no step-sway, pose-error or margin), used only
    for the short ESCAPE leg at 0.12 m/s out of a spot where the robot
    physically stands but the full safety footprint already touches a wall.
    The scan itself is still conservative by about one cell diagonal."""
    def __init__(self,lane_map):
        f=lane_map.config['footprint']; self.base=lane_map
        # The scan's own conservatism (one cell diagonal) is also given back,
        # so this is the physical body radius against walls/furniture.
        fs=lane_map.free_space; scan=math.sqrt(2)*fs.resolution if fs is not None else 0.
        self.relief=float(f['step_sway_m'])+float(f['margin_m'])+float(f['pose_error_m'])+scan
    def __getattr__(self,name): return getattr(self.base,name)
    @property
    def radius(self): return self.base.radius-self.relief
    def safe(self,p,extra=0): return self.base.safe(p,extra-self.relief)
    def safe_static(self,p,extra=0): return self.base.safe_static(p,extra-self.relief)


class FreeSpaceLeg:
    """Edge grid for a REJOIN/ESCAPE leg: exact checks against the same LaneMap."""
    def __init__(self,base,relaxed=False):
        self.base=base; self.map=RelaxedMap(base.map) if relaxed else base.map; self.resolution=base.resolution
    def __getattr__(self,name): return getattr(self.base,name)
    def segment_free(self,a,b):
        n=max(1,math.ceil(math.dist(a,b)/(self.resolution/3)))
        return all(self.map.safe((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))
    def point_free(self,p): return self.map.safe(p)


class LiveLeg:
    """Edge grid that always checks against the controller's newest map, so a
    person or box seen after planning is still respected by the monitor."""
    def __init__(self,source,relaxed=False): self.source=source; self.relaxed=relaxed
    @property
    def map(self):
        m=self.source().map
        return RelaxedMap(m) if self.relaxed else m
    @property
    def resolution(self): return self.source().resolution
    def segment_free(self,a,b):
        m=self.map; n=max(1,math.ceil(math.dist(a,b)/(self.resolution/3)))
        return all(m.safe((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))
    def point_free(self,p): return self.map.safe(p)
