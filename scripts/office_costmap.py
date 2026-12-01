"""Local occupancy from live PhysX hits; lateral alternatives for blocked commands."""
import math
import numpy as np
class LocalMap:
    resolution=.1
    def __init__(self):
        from omni.physx import get_physx_scene_query_interface
        self.query=get_physx_scene_query_interface()
        self.grid=np.zeros((101,101),dtype=np.uint8)
        self.points=np.empty((0,2))
    def scan(self,x,y,yaw):
        self.grid.fill(0)
        for i in range(120):
            a=i*math.tau/120
            c,s=math.cos(a+yaw),math.sin(a+yaw)
            for z in (.22,.72,1.0):
                def hit(h):
                    if str(h.rigid_body).startswith('/World/G1') or str(h.collision).startswith('/World/G1'):return True
                    d=h.distance
                    ix=round(50+10*d*math.cos(a));iy=round(50+10*d*math.sin(a))
                    if 0<=ix<=100 and 0<=iy<=100:self.grid[iy,ix]=255
                    return True
                self.query.raycast_all((x,y,z),(c,s,0),5.,hit)
        iy,ix=np.nonzero(self.grid)
        self.points=np.column_stack(((ix-50)*.1,(iy-50)*.1))
    def filter(self,cmd):
        vx,vy,w=cmd
        if not len(self.points) or math.hypot(vx,vy)<.015:return cmd
        for a,b in [(vx,vy),(vx*.5,vy+.22),(vx*.5,vy-.22),(0,.22),(0,-.22)]:
            if all(np.min(np.sum((self.points-[a*t,b*t])**2,axis=1))>.46**2 for t in (.3,.7,1.1,1.6,2.0)):
                return [a,float(np.clip(b,-.3,.3)),w]
        return [0,0,0]
