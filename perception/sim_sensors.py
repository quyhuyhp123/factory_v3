"""Simulated robot sensors in MuJoCo: a 360-degree lidar (Livox MID-360 stand-in)
and a head RGB-D camera (RealSense D435i stand-in) with an object detector.

Only what the sensors could physically observe is reported:
  * lidar: ray hits on visible surfaces (occlusion, range, ring spacing);
  * camera: objects inside the image, not hidden behind others, with distance
    from the depth image. The default detector reads MuJoCo's segmentation
    image (an ideal YOLO: same field of view and occlusion, perfect labels),
    because the primitive test people in this scene are not recognised by the
    trained YOLO model; `detector: "yolo"` runs the real ONNX model instead.
Robot links (geom groups 2-3) are never seen by either sensor.

Objects to pick up (configs/manipulation.json, e.g. the water bottle) carry their own labels
(camera.object_labels): detect_objects() reports them for grasping, detect() never does, so they
are never navigation obstacles.
"""
import math

import mujoco
import numpy as np


def _rays(azimuth_step_deg, elevations_deg):
    az=np.radians(np.arange(0.,360.,azimuth_step_deg)); el=np.radians(np.asarray(elevations_deg,dtype=float))
    A,E=np.meshgrid(az,el)
    return np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],axis=-1).reshape(-1,3)


class SimLidar:
    def __init__(self,model,data,config,body='torso_link'):
        self.model=model; self.data=data; self.config=config
        self.body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,body)
        self.directions=_rays(config['azimuth_step_deg'],config['elevations_deg'])
        self.n=len(self.directions)
        self.geomgroup=np.array([1 if g in config.get('visible_groups',[0,1]) else 0 for g in range(6)],dtype=np.uint8)
        self.geomid=np.zeros(self.n,dtype=np.int32); self.dist=np.zeros(self.n,dtype=np.float64)
        self.rng=np.random.default_rng(0)

    def origin(self):
        R=self.data.xmat[self.body].reshape(3,3)
        return self.data.xpos[self.body]+R@np.asarray(self.config['mount_offset_m'],dtype=float)

    def scan(self):
        """World-frame hit points (N,3) of one sweep (gravity-levelled rings)."""
        o=self.origin()
        mujoco.mj_multiRay(self.model,self.data,o,self.directions.reshape(-1),self.geomgroup,1,-1,
                           self.geomid,self.dist,None,self.n,float(self.config['range_m'][1]))
        hit=(self.geomid>=0)&(self.dist>=self.config['range_m'][0])
        d=self.dist[hit]
        if self.config.get('noise_m',0)>0: d=d+self.rng.normal(0,self.config['noise_m'],d.shape)
        return o,o+self.directions[hit]*d[:,None]


class SimRgbdCamera:
    def __init__(self,model,data,config,camera='head_camera'):
        self.model=model; self.data=data; self.config=config; self.camera=camera
        self.cam=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_CAMERA,camera)
        self.width,self.height=config['width'],config['height']
        self.renderer=mujoco.Renderer(model,height=self.height,width=self.width)
        fovy=math.radians(float(model.cam_fovy[self.cam]))
        self.f=(self.height/2)/math.tan(fovy/2)
        self.labels=dict(config.get('labels',{'bh_':'person','ob_':'box'}))
        # geom id -> (instance body, label) for labelled movable things
        self.geom_label={}
        for g in range(model.ngeom):
            name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,g) or ''
            for prefix,label in self.labels.items():
                if name.startswith(prefix): self.geom_label[g]=(int(model.geom_bodyid[g]),label)
        # geom id -> (body, label) for objects to pick up (kept out of detect())
        self.object_labels=dict(config.get('object_labels',{}))
        self.object_geom={}
        for g in range(model.ngeom):
            name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,g) or ''
            for prefix,label in self.object_labels.items():
                if name.startswith(prefix): self.object_geom[g]=(int(model.geom_bodyid[g]),label)
        self.yolo=None
        if config.get('detector')=='yolo':
            from perception.yolo_config import load_config
            from perception.yolo_detector import YoloOnnx
            ycfg=load_config(); ycfg['provider']=config.get('yolo_provider','cpu'); self.yolo=YoloOnnx(ycfg)
        self.scene_option=mujoco.MjvOption()
        for g in range(6): self.scene_option.geomgroup[g]=1 if g in config.get('visible_groups',[0,1]) else 0
        # Route waypoint dots (sites) are a sim visual aid; a real camera never sees them.
        for g in range(6): self.scene_option.sitegroup[g]=0

    def close(self):
        try: self.renderer.close()
        except Exception: pass

    def pose(self):
        return self.data.cam_xpos[self.cam].copy(),self.data.cam_xmat[self.cam].reshape(3,3).copy()

    def to_world(self,u,v,depth,pose):
        p,R=pose
        local=np.array([(u-self.width/2)/self.f*depth,-(v-self.height/2)/self.f*depth,-depth])
        return p+R@local

    def capture(self,rgb=True):
        """(rgb, depth, seg, pose). rgb is only drawn when asked for (panel camera view)
        or needed (YOLO); seg is None with YOLO.

        GPU cost matters: the viewer shares the GPU, so each draw here waited for it.
          * no shadow / reflection passes: the 4096 px shadow map more than doubled
            the RGB draw; depth and segmentation are bit-identical without them;
          * depth is read from the segmentation draw: mujoco.Renderer draws its depth
            image with the segmentation flags anyway, so one draw gives both images
            (bit-identical to two separate draws)."""
        r=self.renderer
        r.update_scene(self.data,camera=self.camera,scene_option=self.scene_option)  # once for all images
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0
        r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION]=0
        image=r.render().copy() if (rgb or self.yolo is not None) else None
        r.enable_segmentation_rendering()
        try:
            seg=r.render().copy()
            depth=self._depth_of_last_draw()
        finally:
            r.disable_segmentation_rendering()
        return image,depth,(seg if self.yolo is None else None),self.pose()

    def capture_rgb(self,view=None):
        """Colour image only (panel camera view). `view` = (position, R) draws it from that
        pose instead (a stabilised view), with this camera's lens."""
        r=self.renderer
        r.update_scene(self.data,camera=self.camera,scene_option=self.scene_option)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW]=0
        r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION]=0
        if view is not None:
            p,R=view
            for gl in r.scene.camera:          # left/right eye (same in mono)
                gl.pos[:]=p; gl.forward[:]=-R[:,2]; gl.up[:]=R[:,1]
        return r.render().copy()

    def project(self,world,pose):
        """Pixel (u, v) of world points (n, 3) in a camera at `pose`; nan behind it."""
        p,R=pose
        local=(np.asarray(world,dtype=float)-p)@R
        depth=-local[:,2]
        with np.errstate(divide='ignore',invalid='ignore'):
            u=self.width/2+self.f*local[:,0]/depth; v=self.height/2-self.f*local[:,1]/depth
        u[depth<=1e-3]=np.nan; v[depth<=1e-3]=np.nan
        return np.column_stack([u,v])

    def _depth_of_last_draw(self):
        """Metric depth (m) of the frame just drawn: mujoco.Renderer's depth conversion
        (reversed-Z perspective, float32 constants) without drawing again."""
        r=self.renderer
        rect=getattr(r,'_rect',None); context=getattr(r,'_mjr_context',None)
        if rect is None or context is None or r.scene.camera[0].orthographic:   # other MuJoCo build: draw again
            r.disable_segmentation_rendering(); r.enable_depth_rendering()
            try: return r.render().copy()
            finally: r.disable_depth_rendering(); r.enable_segmentation_rendering()
        raw=np.empty((self.height,self.width),dtype=np.float32)
        mujoco.mjr_readPixels(None,raw,rect,context)
        extent=self.model.stat.extent
        znear=np.float32(self.model.vis.map.znear*extent); zfar=np.float32(self.model.vis.map.zfar*extent)
        c_coef=np.float32(-0.5)*(-(zfar+znear)/(zfar-znear))-np.float32(0.5)
        d_coef=np.float32(-0.5)*(-(np.float32(2)*zfar*znear)/(zfar-znear))
        depth=(d_coef/(raw.astype(np.float64)+c_coef)).astype(np.float32)
        if getattr(r,'_gl_context',None) is not None:   # GL images come bottom-up, as in Renderer.render
            depth=np.ascontiguousarray(np.flipud(depth))
        return depth

    def detect(self,rgb,depth,seg,pose):
        """Detections with world position from the depth image."""
        out=[]; lo,hi=self.config.get('depth_range_m',[0.1,10.])
        if self.yolo is not None:
            boxes,_=self.yolo.detect(rgb)
            for b in boxes:
                x0,y0,x1,y1=[int(round(v)) for v in b['bbox_xyxy']]
                cx0,cx1=x0+(x1-x0)//4,x1-(x1-x0)//4; cy0,cy1=y0+(y1-y0)//4,y1-(y1-y0)//4
                patch=depth[max(0,cy0):cy1,max(0,cx0):cx1]; patch=patch[(patch>lo)&(patch<hi)]
                if patch.size<5: continue
                d=float(np.median(patch)); u,v=(x0+x1)/2,(y0+y1)/2
                out.append(self._row(b['class_name'],b['confidence'],[x0,y0,x1,y1],u,v,d,pose))
            return out
        ids=seg[...,0]; types=seg[...,1]
        geoms=(types==int(mujoco.mjtObj.mjOBJ_GEOM))
        instances={}
        present=np.unique(ids[geoms])
        for g in present:
            if int(g) not in self.geom_label: continue
            body,label=self.geom_label[int(g)]
            mask=geoms&(ids==g)
            inst=instances.setdefault(body,[label,np.zeros_like(mask)]); inst[1]|=mask
        for body,(label,mask) in instances.items():
            count=int(mask.sum())
            if count<self.config.get('min_pixels',80): continue
            vs,us=np.nonzero(mask); d=depth[mask]; ok=(d>lo)&(d<hi)
            if ok.sum()<5: continue
            dist=float(np.percentile(d[ok],30))
            if dist>self.config.get('max_range_m',8.): continue
            u,v=float(np.median(us)),float(np.median(vs))
            out.append(self._row(label,.95,[int(us.min()),int(vs.min()),int(us.max()),int(vs.max())],u,v,dist,pose,pixels=count))
        return out

    def detect_objects(self,depth,seg,pose,stride=1):
        """Objects to pick up seen in the segmentation image (empty with YOLO): label, body name,
        pixel box and the visible surface back-projected with the depth image: its world points'
        median (surface_xyz) and highest point (top_z). Occluded or tiny objects are left out."""
        if seg is None or not self.object_geom: return []
        lo,hi=self.config.get('depth_range_m',[0.1,10.])
        ids=seg[::stride,::stride,0]; geoms=seg[::stride,::stride,1]==int(mujoco.mjtObj.mjOBJ_GEOM)
        d=depth[::stride,::stride]
        masks={}
        for g in np.unique(ids[geoms]):
            if int(g) not in self.object_geom: continue
            body,label=self.object_geom[int(g)]
            m=masks.setdefault(body,[label,np.zeros_like(geoms)]); m[1]|=geoms&(ids==g)
        out=[]; p,R=pose
        for body,(label,mask) in masks.items():
            mask=mask&(d>lo)&(d<hi)
            count=int(mask.sum())
            if count<max(5,self.config.get('object_min_pixels',20)//(stride*stride)): continue
            vs,us=np.nonzero(mask); us=us*stride; vs=vs*stride; dd=d[mask].astype(np.float64)
            local=np.stack([(us-self.width/2)/self.f*dd,-(vs-self.height/2)/self.f*dd,-dd],axis=-1)
            world=p+local@R.T
            out.append({'label':label,'name':mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_BODY,body),
                        'bbox_xyxy':[int(us.min()),int(vs.min()),int(us.max()),int(vs.max())],'pixels':count*stride*stride,
                        'surface_xyz':[float(v) for v in np.median(world,axis=0)],'top_z':float(world[:,2].max()),
                        'depth_m':float(np.median(dd))})
        return out

    def _row(self,label,conf,box,u,v,depth,pose,pixels=None):
        world=self.to_world(u,v,depth,pose)
        p,R=pose; forward=-R[:,2]
        bearing=math.degrees(math.atan2(world[1]-p[1],world[0]-p[0])-math.atan2(forward[1],forward[0]))
        bearing=(bearing+180)%360-180
        return {'label':label,'confidence':float(conf),'bbox_xyxy':box,'depth_m':float(depth),
                'world_xy':[float(world[0]),float(world[1])],'bearing_deg':float(bearing),'pixels':pixels}


CLASS_IDS={'person':0,'chair':1,'table':2,'box':3}


def depth_points(camera,depth,seg,pose,detections,stride=4,depth_range=(0.1,8.)):
    """Back-project the depth image (every `stride` pixels) to world points with
    a class id per point: from the segmentation instance (ideal detector) or
    from the detection box a pixel falls in (YOLO). Returns (xyz, class_id, conf)."""
    v,u=np.mgrid[stride//2:camera.height:stride,stride//2:camera.width:stride]
    d=depth[v,u]; ok=(d>depth_range[0])&(d<depth_range[1])
    v,u,d=v[ok],u[ok],d[ok]
    p,R=pose
    local=np.stack([(u-camera.width/2)/camera.f*d,-(v-camera.height/2)/camera.f*d,-d],axis=-1)
    world=p+local@R.T
    cls=np.full(len(d),-1,dtype=np.int16); conf=np.zeros(len(d),dtype=np.float32)
    if seg is not None:
        ids=seg[v,u,0]; types=seg[v,u,1]
        for g,(_,label) in camera.geom_label.items():
            m=(types==int(mujoco.mjtObj.mjOBJ_GEOM))&(ids==g)
            if m.any(): cls[m]=CLASS_IDS.get(label,-1); conf[m]=.95
    else:
        for det in detections:
            x0,y0,x1,y1=det['bbox_xyxy']; m=(u>=x0)&(u<=x1)&(v>=y0)&(v<=y1)&(np.abs(d-det['depth_m'])<.6)
            cls[m]=CLASS_IDS.get(det['label'],-1); conf[m]=det['confidence']
    return world,cls,conf
