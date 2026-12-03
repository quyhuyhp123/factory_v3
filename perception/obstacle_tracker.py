"""Fuse lidar points and camera detections into tracked obstacles.

Robot-agnostic (numpy/scipy only): the same code runs on MuJoCo sensors and on
the real MID-360 + D435i once their data are in the world frame.

  lidar  -> drop floor/ceiling hits and points explained by the static map
         -> grid clusters = obstacles that are NOT in the map (where/how big)
  camera -> labelled detections with depth distance (what it is: person, box)
  fusion -> a cluster takes the label of a camera detection next to it; the
            label stays with the track while the camera looks elsewhere.
Output rows use the navigation obstacle format: id, kind ('human' | 'object'),
label, bounds [[xmin,ymin],[xmax,ymax]], velocity, dynamic, timestamp.
"""
import math

import numpy as np
from scipy import ndimage


class ObstacleTracker:
    def __init__(self,config,static_map=None):
        self.config=config; self.static=static_map
        self.tracks=[]; self.next_id=1
        self.static_mask=None
        if static_map is not None:
            margin=int(math.ceil(config['static_margin_m']/static_map.resolution))
            self.static_mask=ndimage.binary_dilation(static_map.occupied,iterations=max(1,margin))

    def _explained(self,xy):
        if self.static_mask is None: return np.zeros(len(xy),dtype=bool)
        fs=self.static
        r=np.floor((xy[:,1]-fs.origin[1])/fs.resolution).astype(int); c=np.floor((xy[:,0]-fs.origin[0])/fs.resolution).astype(int)
        inside=(r>=0)&(r<fs.height)&(c>=0)&(c<fs.width)
        out=~inside  # outside the scanned building: ignore
        out[inside]=self.static_mask[r[inside],c[inside]]
        return out

    def clusters(self,points):
        """Lidar points (N,3) -> list of (bounds, centroid, count) not in the static map."""
        cfg=self.config; z0,z1=cfg['height_band_m']
        if len(points)==0: return []
        p=points[(points[:,2]>=z0)&(points[:,2]<=z1)]
        if len(p)==0: return []
        xy=p[:,:2][~self._explained(p[:,:2])]
        if len(xy)==0: return []
        cell=cfg['cluster_cell_m']; lo=xy.min(0)-cell
        idx=np.floor((xy-lo)/cell).astype(int)
        grid=np.zeros(idx.max(0)+2,dtype=bool); grid[idx[:,0],idx[:,1]]=True
        labels,n=ndimage.label(ndimage.binary_dilation(grid,iterations=cfg.get('merge_cells',2)),structure=np.ones((3,3)))
        point_label=labels[idx[:,0],idx[:,1]]
        out=[]
        for k in range(1,n+1):
            members=xy[point_label==k]
            if len(members)<cfg['min_points']: continue
            out.append((members.min(0),members.max(0),members.mean(0),len(members)))
        return out

    def update(self,now,lidar_points,detections,robot_xy):
        cfg=self.config; pad=cfg['surface_pad_m']; q=cfg['quantize_m']
        observed=[]
        used=set()
        for lo,hi,centre,count in self.clusters(lidar_points):
            best=None
            for i,d in enumerate(detections):
                gap=math.dist(d['world_xy'],centre)
                if gap<=cfg['label_radius_m'] and (best is None or gap<best[0]): best=(gap,i)
            label=None; distance=None
            if best is not None:
                used.add(best[1]); label=detections[best[1]]['label']; distance=detections[best[1]]['depth_m']
            observed.append(dict(lo=lo-pad,hi=hi+pad,centre=centre,label=label,camera_distance=distance,source='lidar+camera' if label else 'lidar'))
        for i,d in enumerate(detections):
            if i in used: continue
            half=cfg['camera_only_half_m'].get(d['label'],.25); c=np.asarray(d['world_xy'])
            observed.append(dict(lo=c-half,hi=c+half,centre=c,label=d['label'],camera_distance=d['depth_m'],source='camera'))
        # Associate with existing tracks (nearest centre).
        claimed=set()
        for o in observed:
            best=None
            for t in self.tracks:
                if t['id'] in claimed: continue
                gap=math.dist(t['centre'],o['centre'])
                if gap<=cfg['associate_m'] and (best is None or gap<best[0]): best=(gap,t)
            if best is None:
                t=dict(id=f"track_{self.next_id}",first_seen=now,label=None,velocity=np.zeros(2),labelled_at=None,history=[]); self.next_id+=1
                self.tracks.append(t)
            else:
                t=best[1]
            # Velocity over a ~1 s window: the visible surface (and so the cluster
            # centre) shifts as the robot moves, which must not read as walking.
            t['history']=[h for h in t['history'] if now-h[0]<=cfg.get('velocity_window_s',1.)]+[(now,np.asarray(o['centre'],dtype=float))]
            t0,c0=t['history'][0]
            span=now-t0; moved=np.asarray(o['centre'])-c0
            if span>=.6*cfg.get('velocity_window_s',1.) and np.hypot(*moved)>=cfg.get('min_walk_m',.25):
                t['velocity']=moved/span
            else:
                t['velocity']=np.zeros(2)
            t.update(lo=o['lo'],hi=o['hi'],centre=np.asarray(o['centre']),last_seen=now,source=o['source'])
            if o['label']:
                t['label']=o['label']; t['labelled_at']=now; t['camera_distance']=o['camera_distance']
            claimed.add(t['id'])
        self.tracks=[t for t in self.tracks if now-t['last_seen']<=cfg['memory_s']]
        rows=[]
        for t in self.tracks:
            # Lidar sees only the near surface: give known classes at least their
            # real footprint around the centre (a person is ~0.5 m across).
            size=cfg.get('min_size_m',{}).get(t['label'] or 'unknown',0.)
            c=np.asarray(t['centre']); lo=np.minimum(t['lo'],c-size/2); hi=np.maximum(t['hi'],c+size/2)
            lo=np.floor(lo/q)*q; hi=np.ceil(hi/q)*q
            speed=float(np.hypot(*t['velocity']))
            label=t['label'] or 'unknown'
            rows.append({'id':t['id'],'kind':'human' if label=='person' else 'object','label':label,
                         'bounds':[[float(lo[0]),float(lo[1])],[float(hi[0]),float(hi[1])]],
                         'velocity':[float(v) for v in t['velocity']] if speed>cfg['moving_speed_m_s'] else [0.,0.],
                         'dynamic':speed>cfg['moving_speed_m_s'],'timestamp':now,'source':t['source'],
                         'distance_m':float(math.dist(robot_xy,t['centre'])),
                         'camera_distance_m':t.get('camera_distance') if t.get('labelled_at')==now else None,
                         'height_range_m':[0.,1.8]})
        return rows
