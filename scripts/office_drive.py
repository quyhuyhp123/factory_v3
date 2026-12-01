from pathlib import Path
import json,math,os,subprocess
import numpy as np
def drive(app,stage,policy,cfg,deploy,step,folder,smoke,gui):
    from pxr import UsdGeom,Gf,UsdPhysics
    import omni.replicator.core as rep
    from controllers.keyboard_controller import KeyboardController,CarbKeyboardInput
    from office_costmap import LocalMap
    root=Path(__file__).resolve().parents[1]
    keys=KeyboardController(json.loads((root/'configs/keyboard.yaml').read_text()),deploy)
    keys.mapping={k:v for k,v in keys.mapping.items() if v not in ('reset','follow_camera')}
    bridge=CarbKeyboardInput(keys) if gui else None
    keys.set_running(True)
    grid=LocalMap()
    camera=UsdGeom.Camera.Define(stage,'/World/OfficeRobotCamera')
    camera.CreateFocalLengthAttr(16)
    pose=camera.AddTransformOp()
    product=rep.create.render_product(str(camera.GetPath()),(320,240))
    rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach(product)
    exe=os.environ.get('YOLO_PYTHON',r'D:\unitree_g1\.venv\yolo\Scripts\python.exe')
    worker=subprocess.Popen([exe,str(root/'scripts/office_yolo.py')],stdin=subprocess.PIPE,text=True)
    window=None
    if gui:
        import omni.ui as ui
        window=ui.Window('G1 | Live costmap and YOLO',width=320,height=340)
        provider=ui.ByteImageProvider()
        with window.frame:
            with ui.VStack():
                ui.ImageWithProvider(provider,height=245)
                label=ui.Label('Waiting for camera')
                ui.Label('W/S move   A/D turn   Q/E strafe   X stop')
    if smoke:
        obstacle=UsdGeom.Cube.Define(stage,'/World/TestCrossing')
        obstacle.CreateSizeAttr(.52)
        shift=obstacle.AddTranslateOp()
        shift.Set(Gf.Vec3d(16,9.04,.70))
        UsdPhysics.CollisionAPI.Apply(obstacle.GetPrim())
        body=UsdPhysics.RigidBodyAPI.Apply(obstacle.GetPrim());body.CreateKinematicEnabledAttr(True)
    interventions=0
    pending=None;frames=0;tick=0
    try:
        while app.is_running() and (not smoke or tick<180):
            st=policy.feedback.read_feedback();x,y,z=st['base_position_m']
            if z<.45:raise RuntimeError('G1 fell')
            w,i,j,k=st['base_orientation_wxyz'];yaw=math.atan2(2*(w*k+i*j),1-2*(j*j+k*k))
            c,s=math.cos(yaw),math.sin(yaw)
            eye=Gf.Vec3d(x+.16*c,y+.16*s,z+.48)
            pose.Set(Gf.Matrix4d().SetLookAt(eye,eye+Gf.Vec3d(c,s,-.12),Gf.Vec3d(0,0,1)).GetInverse())
            if smoke:
                shift.Set(Gf.Vec3d(min(17.4,16+tick*.014),9.04,.70))
            if tick%5==0:
                grid.scan(x,y,yaw)
                if window:
                    pixels=np.zeros((101,101,4),dtype=np.uint8)
                    pixels[:,:,:3]=(30,34,40);pixels[:,:,3]=255
                    pixels[grid.grid>0]=[245,130,65,255]
                    pixels[49:52,49:52]=[50,220,160,255]
                    provider.set_bytes_data(np.ascontiguousarray(pixels[::-1,::-1].transpose(1,0,2)).reshape(-1).tolist(),[101,101])
            if bridge:bridge.refresh_focus()
            cmd=keys.tick(1/cfg['control_hz']) if not smoke else [.25 if tick>50 else 0,0,0]
            filtered=grid.filter(cmd)
            if not np.allclose(filtered,cmd):interventions+=1
            policy.step(filtered)
            step()
            if worker.poll() is not None:raise RuntimeError('YOLO worker exited')
            if pending and pending.with_suffix('.json').exists():
                if window:
                    detections=json.loads(pending.with_suffix('.json').read_text())['detections']
                    label.text='YOLO: '+(', '.join(d['class'] for d in detections[:5]) or 'no detections')
                frames+=1;pending=None
            if tick%25==0:
                np.save(folder/'costmap.npy',grid.grid)
                data=rgb.get_data()
                if pending is None and data is not None and np.asarray(data).size:
                    pending=folder/'rgb.npy';pending.with_suffix('.json').unlink(missing_ok=True)
                    np.save(pending,np.asarray(data)[:,:,:3]);worker.stdin.write(str(pending)+'\n');worker.stdin.flush()
            tick+=1
        return {'adjusted_commands':interventions,'scans':(tick+4)//5,'occupied_cells':int(grid.grid.sum()//255),'yolo_frames':frames,'final_xyz':[x,y,z]}
    finally:
        worker.stdin.close();worker.wait(timeout=30)
        if bridge:bridge.close()
        rgb.detach(product);product.destroy()


