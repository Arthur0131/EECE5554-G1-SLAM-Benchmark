"""Physics-rate world poses, in metres and xyzw, on Isaac simulation time."""
import csv
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from isaaclab.managers.manager_term_cfg import RecorderTermCfg
from isaaclab.managers.recorder_manager import DatasetExportMode, RecorderManagerBaseCfg, RecorderTerm
from isaacsim.core.simulation_manager import SimulationManager


class SensorGroundTruth(RecorderTerm):
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        env.sensor_ground_truth = self
        self.file = None
        self.robot = None
        self.write_csv = True

    @staticmethod
    def sim_time():
        return SimulationManager.get_simulation_time()

    def start(self, robot, output):
        frames = json.loads((output/'sensor_extrinsics.json').read_text())['frames']
        self.robot = robot
        self.index = robot.body_names.index('torso_link')
        self.offsets = {name: (np.asarray(p['xyz']), Rotation.from_quat(p['xyzw']))
                        for name, p in frames.items()}
        if self.write_csv:
            self.file = (output/'sensor_ground_truth.csv').open('x', newline='', buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow(['sim_time_s','parent','frame','x','y','z','qx','qy','qz','qw'])
        self.sample()

    def sample(self):
        if self.file is None:
            return
        t = self.sim_time()
        # Read the solver directly: Isaac Lab updates its cached scene tensors later.
        pose = self.robot.root_view.get_link_transforms().numpy()[0,self.index]
        pos, rot = pose[:3], Rotation.from_quat(pose[3:])
        self.writer.writerow([t,'world','torso_link',*pos,*rot.as_quat()])
        for name,(offset,local) in self.offsets.items():
            self.writer.writerow([t,'world',name,*(pos+rot.apply(offset)),*(rot*local).as_quat()])

    def record_post_physics_decimation_step(self):
        if self.robot is not None:
            self.sample()
        return None, None

    def close(self, file_path):
        self.robot = None
        if self.file is not None:
            self.file.close()
            self.file = None


def configure_recorder(cfg):
    if os.environ.get('G1_PHASE3_CALIBRATION') == '1':
        cfg.scene.terrain.usd_path = str(Path(__file__).with_name('CalibrationRoom.usda'))
    if cfg.recorders is None:
        cfg.recorders = RecorderManagerBaseCfg()
    if type(cfg.recorders) is not RecorderManagerBaseCfg:
        raise RuntimeError('Unexpected existing recorder configuration')
    cfg.recorders.dataset_export_mode = DatasetExportMode.EXPORT_NONE
    cfg.recorders.sensor_ground_truth = RecorderTermCfg(class_type=SensorGroundTruth)


def start_recording(env, output, *, write_csv=True):
    recorder = env.sensor_ground_truth
    recorder.write_csv = write_csv
    recorder.start(env.scene['robot'], output)
    if os.environ.get('G1_PHASE3_CALIBRATION') == '1':
        import omni.usd
        from phase3.calibration import add_reference_sensor
        add_reference_sensor()
        from pxr import UsdGeom
        stage = omni.usd.get_context().get_stage()
        wall = stage.GetPrimAtPath('/World/ground/terrain/Targets')
        if not wall or not wall.IsA(UsdGeom.Mesh):
            raise RuntimeError('Calibration mesh missing from live terrain')
        cache = UsdGeom.XformCache()
        frames = json.loads((output/'sensor_extrinsics.json').read_text())['frames']
        locations = {}
        for path in [str(wall.GetPath()), frames['g1_lidar']['prim']]:
            matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
            locations[path] = list(matrix.ExtractTranslation())
        (output/'calibration_placement.json').write_text(json.dumps(locations, indent=2))
    return recorder
