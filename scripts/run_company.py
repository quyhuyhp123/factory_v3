from pathlib import Path
import argparse,json,math,re,sys,traceback
from datetime import datetime
PROJECT_ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT_ROOT))
sys.path.insert(0,str(PROJECT_ROOT/'scripts'))

def yaw_of(q):
    w,x,y,z=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--gui',action='store_true')
    parser.add_argument('--manual',action='store_true')
    parser.add_argument('--sensor-test',action='store_true')
    args,_=parser.parse_known_args()
    cfg=json.loads((PROJECT_ROOT/'configs/locomotion.yaml').read_text(encoding='utf-8'))
    deploy=json.loads((PROJECT_ROOT/cfg['deploy_config']).read_text(encoding='utf-8'))
    robot_cfg=json.loads((PROJECT_ROOT/'configs/g1_robot.yaml').read_text(encoding='utf-8'))
    robot_cfg['physics_hz']=cfg['physics_hz']
    robot_cfg['scene_output']='assets/robot/g1_company.usda'
    robot_cfg['self_collision']=cfg['self_collision']
    robot_cfg['floor_size_m']=cfg.get('floor_size_m',6)
    # Exact deploy PD gains are in SDK order, while default q/actions use policy
    # order. Retain physical torque/velocity limits from the robot config.
    original_groups=robot_cfg['actuator_groups']
    groups={}
    for sdk_index,name in enumerate(robot_cfg['sdk_joint_order']):
        source=next(g for g in original_groups.values() if any(re.fullmatch(p,name) for p in g['joint_names_expr']))
        groups[name]={**source,'joint_names_expr':[re.escape(name)],
                      'stiffness':deploy['stiffness'][sdk_index],'damping':deploy['damping'][sdk_index]}
    robot_cfg['actuator_groups']=groups
    robot_cfg['initial_joint_position_rules_rad']={re.escape(n):deploy['default_joint_pos'][i] for i,n in enumerate(cfg['policy_joint_names'])}
    directory=PROJECT_ROOT/'logs/locomotion_runs'/datetime.now().strftime('%Y%m%d_%H%M%S')
    directory.mkdir(parents=True,exist_ok=True)
    report={'status':'starting','run_directory':str(directory),'phases':[],'config':cfg}
    report_path=PROJECT_ROOT/'logs/locomotion_result.json'
    def write_report():
        payload=json.dumps(report,indent=2)
        report_path.write_text(payload,encoding='utf-8')
        (directory/'result.json').write_text(payload,encoding='utf-8')
    write_report()
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':not args.gui,'width':960,'height':720,'renderer':'RaytracedLighting','multi_gpu':False,
        'extra_args':['--/exts/isaacsim.physics.newton/auto_switch_on_startup=false','--/exts/isaacsim.core.simulation_manager/default_engine=physx']})
    try:
        import numpy as np
        import omni.kit.app,omni.timeline,omni.physics.core
        from pxr import UsdGeom,Gf
        from omni.physx import get_physx_interface
        from isaacsim.core.simulation_manager import SimulationManager
        from isaacsim.core.experimental.prims import Articulation
        from controllers.g1_locomotion import G1Locomotion,inverse_rotate_wxyz
        from controllers.g1_joint_targets import as_numpy
        from g1_scene import build_g1_scene
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('isaacsim.pip.onnx',True)
        context=build_g1_scene(app,robot_cfg)
        
        articulation=Articulation(context['root_path'])
        SimulationManager.set_physics_dt(1/cfg['physics_hz'])
        timeline=omni.timeline.get_timeline_interface()
        timeline.play()
        app.update()  # initialize tensor API before the deterministic stepping loop
        timeline.set_auto_update(False)
        policy=G1Locomotion(articulation,cfg)
        if articulation.num_dofs!=29: raise RuntimeError('Unexpected DOF count')
        stiffness,damping=articulation.get_dof_gains()
        actual_kp=as_numpy(stiffness).reshape(-1)[policy.indices]
        actual_kd=as_numpy(damping).reshape(-1)[policy.indices]
        expected_kp=np.array([deploy['stiffness'][i] for i in deploy['joint_ids_map']])
        expected_kd=np.array([deploy['damping'][i] for i in deploy['joint_ids_map']])
        if not np.allclose(actual_kp,expected_kp,rtol=1e-5,atol=1e-4) or not np.allclose(actual_kd,expected_kd,rtol=1e-5,atol=1e-4):
            raise RuntimeError('Runtime PD gains do not match deploy SDK mapping')
        report['runtime_pd_gains_verified']=True
        report['runtime_stiffness_policy_order']=actual_kp.tolist()
        report['runtime_damping_policy_order']=actual_kd.tolist()
        report['joint_drives']=context['joints']
        policy.reset()
        physics_events={'count':0,'dt_sum':0.0,'dt_min':1.0,'dt_max':0.0}
        def physics_event(dt,context):
            physics_events['count']+=1
            physics_events['dt_sum']+=dt
            physics_events['dt_min']=min(physics_events['dt_min'],dt)
            physics_events['dt_max']=max(physics_events['dt_max'],dt)
        subscription=omni.physics.core.get_physics_simulation_interface().subscribe_physics_on_step_events(pre_step=False,order=0,on_update=physics_event)
        stage=context['stage']
        physx=get_physx_interface()
        report['policy_runtime_indices']=policy.indices
        report['initial_base_height_m']=context['height']
        report['supplemental_proxies']=context['added_proxies']
        report['physics_engine']=str(SimulationManager.get_active_physics_engine())
        if args.manual or args.sensor_test or args.gui:
            from office_drive import drive
            def advance():
                for _ in range(cfg['decimation']): SimulationManager.step()
                physx.update_transformations(False,True,True,False)
                app.update()
            summary=drive(app,stage,policy,cfg,deploy,advance,directory,args.sensor_test,args.gui)
            if args.sensor_test and not (summary['occupied_cells'] and summary['yolo_frames']):raise RuntimeError(str(summary))
            report.update(status='passed',sensors=summary);write_report();timeline.stop();return
        target=(17.4,9.05)
        for tick in range(30*cfg['control_hz']):
            state=policy.feedback.read_feedback()
            x,y,z=state['base_position_m']
            dx,dy=target[0]-x,target[1]-y
            distance=math.hypot(dx,dy)
            heading=math.atan2(dy,dx)-yaw_of(state['base_orientation_wxyz'])
            heading=math.atan2(math.sin(heading),math.cos(heading))
            if z<.45: raise RuntimeError('G1 fell')
            reached=distance<.28 and tick>cfg['control_hz']
            command=[0,0,0] if tick<cfg['control_hz'] or reached else [min(.45,distance*.7),0,max(-.45,min(.45,heading))]
            policy.step(command)
            for _ in range(cfg['decimation']): SimulationManager.step()
            physx.update_transformations(False,True,True,False)
            app.update()
            if reached: break
        if not reached: raise RuntimeError(f'Goal timeout at {x}, {y}')
        report.update(status='passed',goal=target,final_position=[x,y,z],distance_m=distance)
        write_report()
        if args.gui:
            timeline.pause()
            while app.is_running(): app.update()
        timeline.stop()
    except BaseException:
        report['status']='failed'
        report['error']=traceback.format_exc()
        write_report()
        print(report['error'],flush=True)
        raise
    finally: app.close()

if __name__=='__main__': main()

