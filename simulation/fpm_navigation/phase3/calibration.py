"""Independent unobstructed RTX sensor in the same six-sided calibration room."""
from pathlib import Path

def add_reference_sensor():
    import omni.graph.core as og
    import omni.usd
    import usdrt
    from pxr import Usd
    from isaacsim.sensors.experimental.rtx import Lidar

    stage = omni.usd.get_context().get_stage()
    path = '/Phase3Bench/Lidar'
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        Lidar.create(path=path, usd_path=str(Path(__file__).with_name('Mid360Approx.usda')),
                     translations=[[1.5, 0., 2.2]], tick_rate=10,
                     aux_output_level='BASIC', accumulate_outputs=True)
        keys = og.Controller.Keys
        og.Controller.edit({'graph_path':'/Phase3BenchGraph','evaluator_name':'execution'}, {
            keys.CREATE_NODES:[
                ('Tick','omni.graph.action.OnPlaybackTick'),
                ('Product','isaacsim.core.nodes.IsaacCreateRenderProduct'),
                ('Publish','isaacsim.ros2.bridge.ROS2RtxLidarHelper')],
            keys.SET_VALUES:[('Product.inputs:cameraPrim',[usdrt.Sdf.Path(path)]),
                             ('Product.inputs:width',1),('Product.inputs:height',1),
                             ('Publish.inputs:type','point_cloud'),
                             ('Publish.inputs:topicName','/phase3/calibration_cloud'),
                             ('Publish.inputs:frameId','phase3_bench'),
                             ('Publish.inputs:selectedMetadata',['Timestamp','Intensity'])],
            keys.CONNECT:[('Tick.outputs:tick','Product.inputs:execIn'),
                          ('Product.outputs:execOut','Publish.inputs:execIn'),
                          ('Product.outputs:renderProductPath','Publish.inputs:renderProductPath')]})
