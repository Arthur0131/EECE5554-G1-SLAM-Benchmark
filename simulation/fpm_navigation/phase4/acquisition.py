"""Phase 4 read-only physics observations and aligned RGB-D outputs."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from phase3.ground_truth import SensorGroundTruth

# Unitree g1_description/g1_29dof.urdf, torso_link -> mid360_link.
MID360_MOUNT = (0.0002835, 0.00003, 0.40618)
SENSORS = ('imu_frame', 'g1_lidar', 'camera_frame')


def add_camera_outputs():
    import os
    if os.environ.get('G1_T9_HEADLESS_RTX') == '1':
        # The rig is attached after scene construction, outside Lab's Camera class.
        # Drive its Kit render products at the existing render_interval.
        from isaaclab.sim import SimulationContext
        from isaaclab_physx.renderers.isaac_rtx_renderer_utils import ensure_isaac_rtx_render_update
        sim = SimulationContext.instance()
        sim.set_setting('/isaaclab/render/rtx_sensors', True)
        sim.add_render_callback('phase4_ros_products', lambda _: ensure_isaac_rtx_render_update(force=True))
    import omni.graph.core as og
    from pxr import Usd
    import omni.usd
    graph = '/G1Phase1Sensors'
    stage = omni.usd.get_context().get_stage()
    keys = og.Controller.Keys
    connections = []
    for name in ('Info', 'Depth'):
        connections.extend([('RGBProduct.outputs:execOut', name+'.inputs:execIn'),
                            ('RGBProduct.outputs:renderProductPath', name+'.inputs:renderProductPath'),
                            ('Context.outputs:context', name+'.inputs:context')])
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        og.Controller.edit(graph, {
            keys.CREATE_NODES:[('Info','isaacsim.ros2.bridge.ROS2CameraInfoHelper'),
                               ('Depth','isaacsim.ros2.bridge.ROS2CameraHelper')],
            keys.CONNECT:[(graph+'/' + src, dst) for src, dst in connections],
            keys.SET_VALUES:[('Info.inputs:topicName','/camera_info'),('Depth.inputs:topicName','/depth'),
                             ('Info.inputs:frameId','camera_frame'),('Depth.inputs:frameId','camera_frame'),
                             ('Depth.inputs:type','depth')] })


class AcquisitionRecorder(SensorGroundTruth):
    def start(self, robot, output):
        # Import after the native Jazzy bridge initializes its bundled Python libraries.
        import omni.usd
        import rclpy
        from rclpy.context import Context
        from pxr import Usd, UsdPhysics
        from sensor_msgs.msg import JointState
        from tf2_msgs.msg import TFMessage
        from geometry_msgs.msg import PoseStamped
        self.context = Context()
        rclpy.init(context=self.context, args=[])
        self.node = rclpy.create_node('g1_physics_acquisition', context=self.context)
        self.joints = self.node.create_publisher(JointState, '/joint_states', 50)
        self.transforms = self.node.create_publisher(TFMessage, '/tf', 50)
        self.truth = {name:self.node.create_publisher(PoseStamped,'/ground_truth/'+name,50) for name in SENSORS}
        self.names = list(robot.joint_names)
        self.links = list(robot.body_names)
        stage = omni.usd.get_context().get_stage()
        root = json.loads((output/'sensor_extrinsics.json').read_text())['root']
        parents = {'pelvis':'world'}
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
            if prim.IsA(UsdPhysics.Joint) and prim.GetName() in self.names:
                joint = UsdPhysics.Joint(prim)
                parent, child = joint.GetBody0Rel().GetTargets()[0].name, joint.GetBody1Rel().GetTargets()[0].name
                parents[child] = parent
        if set(parents) != set(self.links):
            raise ValueError(f'Incomplete articulation tree: {parents}')
        self.parents = [parents[link] for link in self.links]
        self.parent_index = [len(self.links) if name=='world' else self.links.index(name) for name in self.parents]
        # Export the exact loaded joint frames for offline encoder-only FK.
        from pxr import UsdPhysics
        geometry = {}
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
            if prim.GetName() not in self.names or not prim.IsA(UsdPhysics.RevoluteJoint):
                continue
            joint = UsdPhysics.RevoluteJoint(prim)
            q0, q1 = joint.GetLocalRot0Attr().Get(), joint.GetLocalRot1Attr().Get()
            geometry[prim.GetName()] = dict(parent=joint.GetBody0Rel().GetTargets()[0].name,
                child=joint.GetBody1Rel().GetTargets()[0].name, axis=joint.GetAxisAttr().Get(),
                p0=list(joint.GetLocalPos0Attr().Get()), p1=list(joint.GetLocalPos1Attr().Get()),
                q0=[*q0.GetImaginary(),q0.GetReal()], q1=[*q1.GetImaginary(),q1.GetReal()])
        assert set(geometry)==set(self.names)
        (output/'joint_geometry.json').write_text(json.dumps(geometry,indent=2))
        super().start(robot, output)

    def sample(self):
        from rclpy.time import Time
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from sensor_msgs.msg import JointState
        from tf2_msgs.msg import TFMessage
        t = Time(nanoseconds=round(self.sim_time()*1e9)).to_msg()
        view = self.robot.root_view
        msg = JointState()
        msg.header.stamp = t
        msg.header.frame_id = 'pelvis'
        msg.name = self.names
        msg.position = view.get_dof_positions().numpy()[0].tolist()
        msg.velocity = view.get_dof_velocities().numpy()[0].tolist()
        self.joints.publish(msg)
        if round(self.sim_time()*1000) % 5:
            return
        super().sample()
        poses = np.vstack((view.get_link_transforms().numpy()[0], [0,0,0,0,0,0,1]))
        pos, rot = poses[:,:3], Rotation.from_quat(poses[:,3:])
        parent_inv = rot[self.parent_index].inv()
        xyz = parent_inv.apply(pos[:-1]-pos[self.parent_index])
        xyzw = (parent_inv*rot[:-1]).as_quat()
        tree = TFMessage()
        for i, link in enumerate(self.links):
            tr = TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id = t, self.parents[i], link
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = xyz[i]
            q = tr.transform.rotation
            q.x, q.y, q.z, q.w = xyzw[i]
            tree.transforms.append(tr)
        self.transforms.publish(tree)
        for name, pub in self.truth.items():
            offset, local = self.offsets[name]
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = t, 'world'
            v = msg.pose.position
            v.x, v.y, v.z = pos[self.index]+rot[self.index].apply(offset)
            q = msg.pose.orientation
            q.x, q.y, q.z, q.w = (rot[self.index]*local).as_quat()
            pub.publish(msg)

    def close(self, file_path):
        super().close(file_path)
        if hasattr(self, 'node'):
            self.node.destroy_node()
            self.context.try_shutdown()
