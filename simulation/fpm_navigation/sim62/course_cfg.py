"""Single G1, unchanged FPM control interface, referenced custom course."""
import json
from pathlib import Path
from isaaclab.utils import configclass
from fpm.env_cfg import FpmEnvCfg_PLAY

HERE = Path(__file__).resolve().parents[1]


@configclass
class Course62EnvCfg(FpmEnvCfg_PLAY):
    def __post_init__(self):
        super().__post_init__()
        asset = HERE / 'assets' / 'course_environment.usda'
        report = HERE / 'assets' / 'build_report.json'
        if not asset.is_file() or not report.is_file():
            raise FileNotFoundError('Run simulation/run_usd.sh simulation/fpm_navigation/prepare_course.py first')
        build = json.loads(report.read_text())
        self.scene.num_envs = 1
        self.scene.env_spacing = 1.0
        self.scene.terrain.prim_path = '/World/ground'
        self.scene.terrain.terrain_type = 'usd'
        self.scene.terrain.usd_path = str(asset)
        self.scene.terrain.terrain_generator = None
        self.scene.terrain.max_init_terrain_level = None
        self.scene.terrain.debug_vis = False
        # Importer places the wrapper default prim at /World/ground/terrain.
        self.scene.height_scanner.mesh_prim_paths = ['/World/ground/terrain/WalkableQuery']
        self.scene.height_scanner.debug_vis = False
        self.scene.sky_light = None  # Source course already includes dome, sun and indoor lights.
        self.scene.robot.init_state.pos = tuple(build['spawn_position'])
        self.scene.robot.init_state.rot = (0.0, 0.0, 0.0, 1.0)
        self.scene.robot.init_state.lin_vel = (0.0, 0.0, 0.0)
        self.scene.robot.init_state.ang_vel = (0.0, 0.0, 0.0)
        self.curriculum.terrain_levels = None
        self.curriculum.gravity_offset_level = None
        # Deterministic evaluation: retain the actual robot and course materials.
        for name in ('physics_material', 'add_base_mass', 'base_com', 'default_joint_pos_offset',
                     'actuator_pd_gains', 'joint_friction', 'gravity_assist', 'constant_disturbance', 'push_robot'):
            setattr(self.events, name, None)
        self.events.reset_base.params['pose_range'] = {k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
        self.events.reset_base.params['velocity_range'] = {k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
        self.events.reset_robot_joints.params['position_range'] = (1.0, 1.0)
        self.events.reset_robot_joints.params['velocity_range'] = (0.0, 0.0)
        self.commands.base_velocity.ranges.lin_vel_x = (0.0, 0.0)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
        self.commands.base_velocity.ranges.heading = None
        self.commands.base_velocity.rel_standing_envs = 0.0
        self.commands.base_velocity.rel_turning_envs = 0.0
        self.sim.dt = 0.001
        self.decimation = 20
        self.sim.render_interval = 20
        self.scene.height_scanner.update_period = 0.02
        self.scene.contact_forces.update_period = 0.005
        self.episode_length_s = 300.0
        self.viewer.eye = (4.0, -5.0, 3.0)
        self.viewer.lookat = (0.0, 0.0, 0.8)
        # One pinned FPM in this directory; no discovery of newer training runs.
        self.log_dir = str(HERE.parents[1] / 'foothold-prediction-model' / 'demo')
        self.load_run_dir = self.log_dir

        # Public joint layout must match the checkpoint's validated PhysX layout.
        self.scene.robot.joint_ordering = json.loads((HERE/'sim62/joint_order.json').read_text())
