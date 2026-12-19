"""Experimental Sim6.2 / Lab3 port. No fallback to the Sim5.1 environment."""
import argparse,json,sys,math,csv,time,traceback,os
from pathlib import Path
from datetime import datetime,timezone
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
PROJECT=BASE.parents[1]
sys.path.insert(0,str(HERE/'overlay'));sys.path.insert(0,str(BASE))
from importlib.metadata import version
if sys.version_info[:2]!=(3,12) or not os.environ.get('FPM_SIM_VERSION','').startswith('6.2'):
    raise RuntimeError('This entry requires Python3.12 / Isaac Sim6.2; refusing fallback')
from isaaclab.app import AppLauncher
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--scenario',choices=['stand','walk','entry-stairs','indoor','course'],default='stand')
p.add_argument('--speed',type=float,default=.3)
p.add_argument('--stair-speed',type=float,default=.25)
p.add_argument('--turn-speed',type=float,default=.6,help='Yaw command limit, rad/s; maximum 1.0')
p.add_argument('--max-seconds',type=float,default=None)
p.add_argument('--gui-course', choices=('preview','full'), help='Track the robot in the desktop course viewport')
p.add_argument('--tracking-only', action='store_true', help='Keep trajectory and run report while publishing live sensors')
p.add_argument('--real-time',action='store_true')
p.add_argument('--headless', action='store_true', help='Compatibility alias for --viz none')
AppLauncher.add_app_launcher_args(p)
a=p.parse_args()
if a.gui_course:
    if a.scenario != 'course' or a.headless or a.visualizer not in (None, ['kit']):
        p.error('--gui-course requires the course scenario and Kit viewport')
    if a.gui_course == 'preview':
        a.max_seconds = 12.0
if a.max_seconds is None:
    a.max_seconds = {'stand':15.,'walk':25.,'entry-stairs':90.,'indoor':180.,'course':600.}[a.scenario]
if not math.isfinite(a.max_seconds) or a.max_seconds <= 0:
    p.error('--max-seconds must be finite and positive')
if not math.isfinite(a.turn_speed) or not 0 < a.turn_speed <= 1:
    p.error('Require 0 < turn-speed <= 1 rad/s')
if not all(math.isfinite(v) for v in (a.speed,a.stair_speed)) or not 0 < a.stair_speed <= a.speed <= 1:
    p.error('Require finite 0 < stair-speed <= speed <= 1 m/s')
if a.scenario == 'walk' and a.max_seconds < 25:
    p.error('Walk requires at least 25 seconds for stand/walk/hold phases')
# Lab3 selects a visible viewport through --viz kit; it no longer adds --headless.
if a.headless:
    if a.visualizer and a.visualizer != ['none']:
        p.error('--headless cannot be combined with a visible --viz backend')
    a.visualizer = ['none']
elif a.visualizer is None:
    a.visualizer = ['kit']
output=BASE/'sim62_runs'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');output.mkdir(parents=True)
report={'runtime':'IsaacSim6.2/Lab3','status':'STARTING','scenario':a.scenario,'model_loaded':False,'policy_executed':False,'walking_validated':False,'steps':0}
if a.tracking_only:
    report.update(tracking_only=True, max_seconds=a.max_seconds, gui_course=a.gui_course)
    print(f'[SIM62] Full-test output: {output}', flush=True)
def save(): (output/'run.json').write_text(json.dumps(report,indent=2,default=str)+'\n')
def tensor(x): return getattr(x,'torch',x)
save();app=env=log=None
samples=[]
gait_stream=None
try:
    print(f'[SIM62] Starting runtime; visualizers={a.visualizer}',flush=True)
    app=AppLauncher(a).app
    if a.gui_course and a.headless:
        raise RuntimeError('The local Kit viewport is required for --gui-course')
    import gymnasium as gym
    import torch
    from course_cfg import Course62EnvCfg
    from policy import load_actor
    from course_controller import CourseController
    from isaaclab.utils.math import euler_xyz_from_quat
    from fpm.mdp.observations import _STATE
    cfg=Course62EnvCfg();cfg.seed=42;cfg.sim.device=a.device
    cfg.episode_length_s=a.max_seconds+30
    cfg.commands.base_velocity.debug_vis=False
    route=None
    if a.scenario in ['entry-stairs','indoor']:
        cfg.scene.robot.init_state.pos=(12.5,1.4,.78) if a.scenario=='entry-stairs' else (12.5,4.1,1.31)
        cfg.scene.robot.init_state.rot=(0.,0.,math.sin(math.pi/4),math.cos(math.pi/4))
        route=BASE/('entry_stairs_route.json' if a.scenario=='entry-stairs' else 'indoor_route.json')
    elif a.scenario=='course':
        route=BASE.parent/'course_route.json'
        from isaaclab_visualizers.kit.kit_visualizer_cfg import KitVisualizerCfg
        cfg.sim.default_visualizer_cfg=KitVisualizerCfg(eye=(22.,-15.,20.),lookat=(6.25,6.25,.5))
        if a.gui_course:
            cfg.sim.default_visualizer_cfg = KitVisualizerCfg(
                origin_type='asset', origin_track_path='robot',
                eye=(-2.4, -3.0, 1.3), lookat=(0.15, 0.0, 0.05))
        cfg.viewer=None
    controller=CourseController(route,a.speed,'CCW',a.stair_speed,turn_speed=a.turn_speed) if route else None
    from isaaclab.envs import ManagerBasedRLEnv
    phase3 = os.environ.get('G1_PHASE3') == '1'
    phase4 = os.environ.get('G1_PHASE4') == '1'
    if phase4 and not phase3:
        raise ValueError('Phase 4 requires Phase 3 sensors')
    if phase3:
        from phase3.ground_truth import configure_recorder, start_recording
        configure_recorder(cfg)
        if phase4:
            from phase4.acquisition import AcquisitionRecorder, MID360_MOUNT, add_camera_outputs
            cfg.recorders.sensor_ground_truth.class_type = AcquisitionRecorder
    env=ManagerBasedRLEnv(cfg=cfg)
    print('[SIM62] Environment created; resetting',flush=True)
    obs,_=env.reset();robot=env.scene['robot'];command=env.command_manager.get_term('base_velocity')
    print('[SIM62] Reset complete; validating native interfaces',flush=True)
    if phase3:
        from sensors_phase1.graph import attach
        from contextlib import nullcontext
        from tempfile import TemporaryDirectory
        # The bridge needs the extrinsics manifest only during rig setup.
        with TemporaryDirectory() if a.tracking_only else nullcontext(output) as rig_directory:
            rig_output = Path(rig_directory)
            attach(env, rig_output, lidar_profile=BASE/'phase3'/'Mid360Approx.usda',
                   mount_xyz=MID360_MOUNT if phase4 else None)
            if phase4:
                add_camera_outputs()
            recorder = start_recording(env, rig_output, write_csv=not a.tracking_only)
    elif os.environ.get('G1_PHASE1_SENSORS') == '1':
        from sensors_phase1.graph import attach
        attach(env, output)
    expected=json.loads((HERE/'joint_order.json').read_text())
    if list(robot.joint_names)!=expected:raise RuntimeError('Joint layout mismatch; refusing policy actions')
    actor=load_actor(PROJECT/'foothold-prediction-model/demo/model_10000.pt',env.device)
    env.observation_manager.compute()
    expected_fpm=(PROJECT/'foothold-prediction-model/demo/foot_model_10002.pt').resolve()
    if _STATE.model is None or Path(_STATE.model_path).resolve()!=expected_fpm:raise RuntimeError('FPM missing; refusing bootstrap footholds')
    term=env.action_manager.get_term('joint_pos')
    if list(term._joint_names)!=expected:
        raise RuntimeError('Action term ordering differs from checkpoint layout')
    names=env.observation_manager.active_terms['policy']
    dims=env.observation_manager.group_obs_term_dim['policy']
    expected_names=['base_lin_vel','base_ang_vel','projected_gravity','velocity_commands','joint_pos','joint_vel','actions','foothold_scan']
    if names!=expected_names or [math.prod(d) for d in dims]!=[3,3,3,3,29,29,29,102]:
        raise RuntimeError('Native policy observation layout differs from checkpoint')
    if cfg.observations.policy.base_ang_vel.scale!=.2 or cfg.observations.policy.joint_vel.scale!=.05 or cfg.observations.policy.enable_corruption:
        raise RuntimeError('Actor observation scaling/corruption differs from inference baseline')
    if cfg.actions.joint_pos.scale!=.25 or cfg.sim.dt!=.001 or cfg.decimation!=20:
        raise RuntimeError('Native action scale or physics timestep changed')
    import hashlib
    report.update(policy_sha256=hashlib.sha256((PROJECT/'foothold-prediction-model/demo/model_10000.pt').read_bytes()).hexdigest(),fpm_path=str(expected_fpm),fpm_sha256=hashlib.sha256(expected_fpm.read_bytes()).hexdigest(),observation_terms=names,observation_dimensions=dims)
    report.update(model_loaded=True,quaternion_order='xyzw',joint_names=robot.joint_names,policy_dt=env.step_dt,physics_dt=cfg.sim.dt)
    if abs(env.step_dt-.02)>1e-8:raise RuntimeError('Policy timing mismatch')
    if route:
        report['route_file']=str(route)
        report['route_sha256']=hashlib.sha256(route.read_bytes()).hexdigest()
        report['speeds_mps']={'normal':a.speed,'stairs':a.stair_speed}
        report['turn_speed_rad_s']=a.turn_speed
        print(f'[SIM62] Following {route}; normal={a.speed}, stairs={a.stair_speed} m/s',flush=True)
    log=(output/'tracking.csv').open('w',newline='');writer=csv.writer(log);writer.writerow(['time_s','x','y','z','yaw','vx','vy','wz','done','segment','phase','cross_track_m','progress_m'])
    contact_sensor=env.scene['contact_forces']
    feet=['left_ankle_roll_link','right_ankle_roll_link']
    foot_indices=[contact_sensor.body_names.index(name) for name in feet]
    link_indices=[robot.body_names.index(name) for name in feet]
    gait_stream=(output/'gait.csv').open('x',newline='')
    gait=csv.writer(gait_stream)
    gait.writerow(['time_s','roll_rad','pitch_rad','tilt_rad','left_fx_N','left_fy_N','left_fz_N','right_fx_N','right_fy_N','right_fz_N','left_x','left_y','left_z','right_x','right_y','right_z'])
    report.update(contact_links=feet,gait_sample_hz=50,contact_sensor_period_s=cfg.scene.contact_forces.update_period,acceleration_limit_m_s2=.5,seed=cfg.seed)
    finished=None
    with torch.inference_mode():
        while app.is_running():
            start=time.monotonic();now=report['steps']*.02
            if now>=a.max_seconds and a.gui_course=='preview':
                report['status']='GUI_PREVIEW_WINDOW_COMPLETED'
                break
            if now>=a.max_seconds:
                report['status']=('STAND_WINDOW_COMPLETED_REQUIRES_REVIEW' if a.scenario=='stand' else 'WALK_AND_HOLD_WINDOW_COMPLETED_REQUIRES_REVIEW' if a.scenario=='walk' else 'TIME_LIMIT_INCOMPLETE');break
            pose_time = recorder.sim_time() if phase3 else now
            pos=tensor(robot.data.root_pos_w)[0].cpu().tolist()
            quat=tensor(robot.data.root_quat_w)
            yaw=euler_xyz_from_quat(quat)[2][0].item()
            roll,pitch,_=euler_xyz_from_quat(quat)
            xyzw=quat[0].tolist()
            tilt=math.acos(min(1.,max(-1.,1.-2.*(xyzw[0]**2+xyzw[1]**2))))
            forces=tensor(contact_sensor.data.net_forces_w)[0,foot_indices].detach().cpu().reshape(-1).tolist()
            feet_xyz=robot.root_view.get_link_transforms().numpy()[0,link_indices,:3].reshape(-1).tolist()
            gait.writerow([pose_time,float(roll[0]),float(pitch[0]),tilt,*forces,*feet_xyz])
            velocity=(0.,0.,0.)
            route_state={'segment':'','phase':'stand','cross_track_m':0.,'progress_m':0.}
            if now>=5:
                if controller:
                    velocity,route_state=controller.update(*pos[:2],yaw,now,.02)
                    report['last_route_state']=route_state
                elif a.scenario=='walk':velocity=(a.speed,0.,0.) if now<15 else (0.,0.,0.)
            command.vel_command_b[0]=torch.tensor(velocity,device=env.device)
            obs=env.observation_manager.compute()
            policy_obs=tensor(obs['policy'])
            if policy_obs.shape!=(1,201) or not torch.isfinite(policy_obs).all():raise RuntimeError('Invalid native policy observations')
            if not torch.isfinite(tensor(robot.data.root_state_w)).all() or not torch.isfinite(tensor(robot.data.joint_pos)).all() or not torch.isfinite(tensor(robot.data.joint_vel)).all():
                raise RuntimeError('Invalid raw physics state')
            if not torch.allclose(policy_obs[0,9:12],command.vel_command_b[0]):
                raise RuntimeError('Actor did not receive current trajectory command')
            actions=actor(policy_obs)
            if actions.shape!=(1,29) or not torch.isfinite(actions).all():raise RuntimeError('Invalid actor output')
            if not a.tracking_only and report['steps']%5==0:
                samples.append({name:tensor(value).detach().cpu().numpy().copy() for name,value in {
                    'root_state_xyzw':robot.data.root_state_w,
                    'joint_position':robot.data.joint_pos,'joint_velocity':robot.data.joint_vel,
                    'joint_target':robot.data.joint_pos_target,'actor_input':policy_obs,'actor_output':actions,
                    'ray_hits_w':env.scene['height_scanner'].data.ray_hits_w}.items()})
            _,_,terminated,truncated,_=env.step(actions)
            done=bool(tensor(terminated).any() or tensor(truncated).any())
            report.update(policy_executed=True,steps=report['steps']+1)
            writer.writerow([pose_time,*pos,yaw,*velocity,done,route_state['segment'],route_state['phase'],route_state['cross_track_m'],route_state['progress_m']]);log.flush()
            if done:
                report['termination_terms'] = [name for name, values in env.termination_manager.get_active_iterable_terms(0) if any(values)]
                raise RuntimeError('Episode terminated/reset')
            if controller and controller.completed:
                if finished is None:finished=now
                if now-finished>=10:report['status']='ROUTE_AND_HOLD_COMPLETED_REQUIRES_REVIEW';break
            if report['steps']%250==0:print('[SIM62]',now,pos,velocity,flush=True);save()
            if a.real_time:time.sleep(max(0.,.02-(time.monotonic()-start)))
    if report['status']=='STARTING':report['status']='WINDOW_CLOSED_INCOMPLETE'
except BaseException as error:
    report.update(status='FAILED',error=repr(error));(output/'error.txt').write_text(traceback.format_exc())
    traceback.print_exc()
    print(f'[SIM62] Failure details saved to {output}', file=sys.stderr, flush=True)
    raise
finally:
    if gait_stream:gait_stream.close()
    if log:log.close()
    if samples:
        try:
            import numpy as np
            np.savez_compressed(output/'telemetry.npz', **{key:np.stack([row[key] for row in samples]) for key in samples[0]})
            report['telemetry']={'file':'telemetry.npz','sample_hz':10,'quaternion_order':'xyzw','samples':len(samples)}
        except Exception as telemetry_error:
            report['telemetry_error']=repr(telemetry_error)
    save()
    try:
        if env is not None:
            env.close()
    except BaseException as close_error:
        report['cleanup_error']=repr(close_error)
        report['status']='FAILED'
        save()
        traceback.print_exc()
    finally:
        if app is not None:
            app.close(exit_code=0 if report['status'] in {'GUI_PREVIEW_WINDOW_COMPLETED','STAND_WINDOW_COMPLETED_REQUIRES_REVIEW','WALK_AND_HOLD_WINDOW_COMPLETED_REQUIRES_REVIEW','ROUTE_AND_HOLD_COMPLETED_REQUIRES_REVIEW'} else 1)
