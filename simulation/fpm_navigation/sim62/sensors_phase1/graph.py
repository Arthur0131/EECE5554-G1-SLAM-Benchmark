"""Phase-one observation-only rig, composed onto one live G1 in the session layer."""
from pathlib import Path
import math

def attach(env, output, *, lidar_profile=None, mount_xyz=None):
    import json
    import os
    import omni.usd
    import omni.kit.app
    import omni.graph.core as og
    import usdrt
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    evidence = os.environ.get('G1_PHASE1_EVIDENCE')
    if evidence:
        (Path(evidence)/'run_directory.txt').write_text(str(output.resolve()))
    stage = omni.usd.get_context().get_stage()
    robot = env.scene['robot']
    # Resolve the configuration's namespace pattern after Isaac Lab has spawned it.
    from isaaclab.sim import find_matching_prim_paths
    roots = find_matching_prim_paths(robot.cfg.prim_path)
    if len(roots) != 1:
        raise RuntimeError(f'Expected exactly one spawned robot: {roots}')
    root = str(roots[0])
    torso = root + '/torso_link'
    mount = torso + '/mid360_link'
    if not stage.GetPrimAtPath(root+'/pelvis').HasAPI(UsdPhysics.ArticulationRootAPI):
        raise RuntimeError('Missing expected articulation API on pelvis')
    if not stage.GetPrimAtPath(mount):
        raise RuntimeError(f'Missing lidar mount {mount}')
    ext = omni.kit.app.get_app().get_extension_manager()
    for name in ('isaacsim.sensors.experimental.physics','isaacsim.sensors.experimental.rtx',
                 'isaacsim.core.nodes','isaacsim.sensors.physics.nodes','isaacsim.ros2.bridge'):
        ext.set_extension_enabled_immediate(name, True)
        if not ext.is_extension_enabled(name):
            raise RuntimeError('Extension unavailable: '+name)
    from isaacsim.sensors.experimental.physics import IMU
    from isaacsim.sensors.experimental.rtx import Lidar
    rig = mount+'/BenchmarkRig'
    camera_mount = torso+'/d435_link'
    graph = '/G1Phase1Sensors'
    if any(stage.GetPrimAtPath(p) for p in (rig,camera_mount,graph)):
        raise RuntimeError('Sensor integration path already occupied')
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        camera = stage.DefinePrim(camera_mount,'Xform')
        camera.GetReferences().AddReference(str(Path(__file__).with_name('rig.usda')))
        rgb = camera_mount+'/RGB'
        if not stage.GetPrimAtPath(rgb).IsA(UsdGeom.Camera):
            raise RuntimeError('RGB layer did not compose')
        # Cancel the flipped axes of the existing USD mount; retain its measured origin.
        local = UsdGeom.Xformable(stage.GetPrimAtPath(mount)).GetLocalTransformation()
        desired = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(0,1,0),math.degrees(.04014257279586953)))
        origin = local.ExtractTranslation() if mount_xyz is None else Gf.Vec3d(*mount_xyz)
        desired.SetTranslateOnly(origin)
        UsdGeom.Xform.Define(stage,rig).AddTransformOp().Set(desired*local.GetInverse())
        lidar = rig+'/Lidar'
        imu = torso+'/BenchmarkMid360IMU'
        profile = lidar_profile or Path(__file__).with_name('Example_Rotary.usda')
        if lidar_profile is not None and not profile.is_file():
            raise FileNotFoundError(profile)
        lidar_source = {'usd_path':str(profile)} if profile.exists() else {'config':'Example_Rotary'}
        Lidar.create(path=lidar, tick_rate=10, accumulate_outputs=True, aux_output_level='BASIC', **lidar_source)
        # Livox Mid-360 user manual: IMU origin in point-cloud coordinates, metres.
        # Bind directly to the existing physical torso, using the equivalent local pose.
        if not stage.GetPrimAtPath(torso).HasAPI(UsdPhysics.RigidBodyAPI):
            raise RuntimeError('Expected an existing rigid torso for the IMU')
        if stage.GetPrimAtPath(imu):
            raise RuntimeError('IMU path already occupied')
        imu_origin = desired.Transform(Gf.Vec3d(.011, .02329, -.04412))
        imu_rotation = desired.ExtractRotationQuat()
        IMU.create(imu, translations=[list(imu_origin)],
                   orientations=[[imu_rotation.GetReal(), *imu_rotation.GetImaginary()]])
        cache = UsdGeom.XformCache()
        poses = {}
        for key,path in [('g1_lidar',lidar),('imu_frame',imu),('camera_frame',rgb)]:
            relative,_ = cache.ComputeRelativeTransform(stage.GetPrimAtPath(path),stage.GetPrimAtPath(torso))
            # ROS optical X-right Y-down Z-forward, USD camera X-right Y-up Z-back.
            if key=='camera_frame':
                relative=Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(1,0,0),180))*relative
            q=relative.ExtractRotationQuat().GetNormalized()
            poses[key]={'prim':path,'xyz':list(relative.ExtractTranslation()),'xyzw':[*q.GetImaginary(),q.GetReal()]}
        if not Gf.IsClose(Gf.Vec3d(*poses['g1_lidar']['xyz']),origin,1e-5):
            raise RuntimeError('Unexpected lidar mount translation')
        (output/'sensor_extrinsics.json').write_text(json.dumps({'root':root,'parent':'torso_link','frames':poses},indent=2))
        build_graph(graph,rgb,lidar,imu,poses)
    print('[RIG] Installed on '+root+'; frames: '+str(poses),flush=True)


def build_graph(graph,rgb,lidar,imu,poses):
    import omni.graph.core as og
    import usdrt
    keys=og.Controller.Keys
    nodes=[('Tick','omni.graph.action.OnPlaybackTick'),('Context','isaacsim.ros2.bridge.ROS2Context'),
           ('Time','isaacsim.core.nodes.IsaacReadSimulationTime'),('Clock','isaacsim.ros2.bridge.ROS2PublishClock'),
           ]
    edges=[('Tick.outputs:tick','Clock.inputs:execIn'),('Time.outputs:simulationTime','Clock.inputs:timeStamp')]
    values=[]
    for name,path,node_type,topic,frame in [
            ('RGB',rgb,'ROS2CameraHelper','/rgb','camera_frame'),
            ('Cloud',lidar,'ROS2RtxLidarHelper','/point_cloud','g1_lidar')]:
        rp=name+'Product'
        nodes.extend([(rp,'isaacsim.core.nodes.IsaacCreateRenderProduct'),(name,'isaacsim.ros2.bridge.'+node_type)])
        edges.extend([('Tick.outputs:tick',rp+'.inputs:execIn'),(rp+'.outputs:execOut',name+'.inputs:execIn'),
                      (rp+'.outputs:renderProductPath',name+'.inputs:renderProductPath')])
        values.extend([(rp+'.inputs:cameraPrim',[usdrt.Sdf.Path(path)]),(name+'.inputs:topicName',topic),
                       (name+'.inputs:frameId',frame),(name+'.inputs:resetSimulationTimeOnStop',False)])
    values.extend([('RGBProduct.inputs:width',1280),('RGBProduct.inputs:height',720),('RGB.inputs:type','rgb'),
                   ('CloudProduct.inputs:width',1),('CloudProduct.inputs:height',1),('Cloud.inputs:type','point_cloud'),
                   ('Cloud.inputs:selectedMetadata',['Timestamp','Intensity'])])
    for index,(frame,pose) in enumerate(poses.items()):
        tf = 'StaticTF'+str(index)
        nodes.append((tf,'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'))
        values.extend([(tf+'.inputs:staticPublisher',True),(tf+'.inputs:topicName','/tf_static'),
                       (tf+'.inputs:parentFrameId','torso_link'),(tf+'.inputs:childFrameId',frame),
                       (tf+'.inputs:translation',pose['xyz']),(tf+'.inputs:rotation',pose['xyzw'])])
        edges.extend([('Tick.outputs:tick',tf+'.inputs:execIn'),('Time.outputs:simulationTime',tf+'.inputs:timeStamp'),
                      ('Context.outputs:context',tf+'.inputs:context')])
    for node in ('Clock','RGB','Cloud'):
        edges.append(('Context.outputs:context',node+'.inputs:context'))
    og.Controller.edit({'graph_path':graph,'evaluator_name':'execution'},
                       {keys.CREATE_NODES:nodes, keys.SET_VALUES:values, keys.CONNECT:edges})

    # Physics callbacks use their own on-demand graph at physics cadence.
    imu_edges=[('Physics.outputs:step','Gate.inputs:execIn'), ('Gate.outputs:execOut','Read.inputs:execIn'),
               ('Read.outputs:execOut','Publish.inputs:execIn'),
               ('Read.outputs:sensorTime','Publish.inputs:timeStamp'),
               ('Context.outputs:context','Publish.inputs:context')]
    for source,target in [('angVel','angularVelocity'),('linAcc','linearAcceleration'),('orientation','orientation')]:
        imu_edges.append((f'Read.outputs:{source}',f'Publish.inputs:{target}'))
    og.Controller.edit({'graph_path':graph+'IMU','evaluator_name':'execution',
                        'pipeline_stage':og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND},
                       {keys.CREATE_NODES:[('Physics','isaacsim.core.nodes.OnPhysicsStep'),
                                           ('Context','isaacsim.ros2.bridge.ROS2Context'),
                                           ('Gate','isaacsim.core.nodes.IsaacSimulationGate'), ('Read','isaacsim.sensors.physics.IsaacReadIMU'),
                                           ('Publish','isaacsim.ros2.bridge.ROS2PublishImu')],
                        keys.SET_VALUES:[('Gate.inputs:step',5), ('Read.inputs:imuPrim',[usdrt.Sdf.Path(imu)]),
                                         ('Read.inputs:readGravity',True),('Publish.inputs:topicName','/imu/data'),
                                         ('Publish.inputs:frameId','imu_frame')],keys.CONNECT:imu_edges})
