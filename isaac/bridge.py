"""Connect the repair_shop USD to the team's standard ROS topics (Isaac Sim 5.1)."""
import argparse
import math
from pathlib import Path
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mobile_manipulator_set.model import ARM, GRIP, WHEELS


def resolve(root, name):
    path = Path(name).expanduser()
    return path if path.is_absolute() else (root / path).resolve()


def read_config(config_file, overrides, robot_id):
    team = yaml.safe_load(config_file.read_text())
    robot = next((robot for robot in team['robots'] if robot['name'] == robot_id), None)
    if robot is None:
        raise ValueError(f'{robot_id} is missing from the team configuration')
    root = config_file.resolve().parent
    env = resolve(root, overrides.shop_usd or team['env_usd'])
    asset = resolve(root, overrides.robot_usd or robot['usd'])
    items = [(item['id'], resolve(root, item['usd']))
             for item in team.get('items', ()) if overrides.with_items]
    for path in (env, asset, *(path for _, path in items)):
        if not path.is_file():
            raise FileNotFoundError(f'configure an accessible team USD: {path}')
    camera = team.get('camera', {})
    resolution = (int(camera.get('width', 640)), int(camera.get('height', 480)))
    rate = float(camera.get('rate_hz', 5.))
    if min(resolution) <= 0 or not 0. < rate <= 60.:
        raise ValueError('camera dimensions and rate must be valid for the 60 Hz physics clock')
    return env, asset, items, robot['spawn'], resolution, rate


def setup_graph(articulation, chassis, tcp, optical, camera, namespace, resolution, rate):
    import omni.graph.core as og
    from pxr import Sdf

    keys = og.Controller.Keys
    bridge, core = 'isaacsim.ros2.bridge', 'isaacsim.core.nodes'
    nodes = [('Tick', 'omni.graph.action.OnPlaybackTick'),
             ('Time', f'{core}.IsaacReadSimulationTime'),
             ('Clock', f'{bridge}.ROS2PublishClock'),
             ('PublishJoints', f'{bridge}.ROS2PublishJointState'),
             ('SubscribeJoints', f'{bridge}.ROS2SubscribeJointState'),
             ('Actuate', f'{core}.IsaacArticulationController'),
             ('ComputeOdom', f'{core}.IsaacComputeOdometry'),
             ('Odom', f'{bridge}.ROS2PublishOdometry'),
             ('OdomTF', f'{bridge}.ROS2PublishRawTransformTree'),
             ('RobotTF', f'{bridge}.ROS2PublishTransformTree'),
             ('Render', f'{core}.IsaacCreateRenderProduct')]
    tick = 'Tick.outputs:tick'
    clock = 'Time.outputs:simulationTime'
    connections = [(tick, f'{node}.inputs:execIn') for node in
                   ('Clock', 'PublishJoints', 'SubscribeJoints', 'Actuate', 'ComputeOdom', 'RobotTF', 'Render')]
    connections += [(clock, f'{node}.inputs:timeStamp') for node in
                    ('Clock', 'PublishJoints', 'RobotTF', 'Odom', 'OdomTF')]
    connections += [(f'SubscribeJoints.outputs:{port}', f'Actuate.inputs:{port}') for port in
                    ('jointNames', 'positionCommand', 'velocityCommand', 'effortCommand')]
    connections += [('ComputeOdom.outputs:execOut', f'{node}.inputs:execIn') for node in ('Odom', 'OdomTF')]
    connections += [(f'ComputeOdom.outputs:{port}', f'Odom.inputs:{port}') for port in
                    ('position', 'orientation', 'linearVelocity', 'angularVelocity')]
    connections += [('ComputeOdom.outputs:position', 'OdomTF.inputs:translation'),
                    ('ComputeOdom.outputs:orientation', 'OdomTF.inputs:rotation')]
    width, height = resolution
    settings = [
        ('Clock.inputs:topicName', '/clock'),
        ('PublishJoints.inputs:targetPrim', [Sdf.Path(articulation)]),
        ('PublishJoints.inputs:nodeNamespace', namespace),
        ('PublishJoints.inputs:topicName', 'joint_states'),
        ('SubscribeJoints.inputs:nodeNamespace', namespace),
        ('SubscribeJoints.inputs:topicName', 'joint_command'),
        ('Actuate.inputs:robotPath', articulation),
        ('ComputeOdom.inputs:chassisPrim', [Sdf.Path(chassis)]),
        ('Odom.inputs:nodeNamespace', namespace), ('Odom.inputs:topicName', 'odom'),
        ('Odom.inputs:odomFrameId', 'odom'), ('Odom.inputs:chassisFrameId', 'chassis_link'),
        ('OdomTF.inputs:parentFrameId', 'odom'), ('OdomTF.inputs:childFrameId', 'chassis_link'),
        ('RobotTF.inputs:parentPrim', [Sdf.Path(chassis)]),
        ('RobotTF.inputs:targetPrims', [Sdf.Path(tcp), Sdf.Path(optical)]),
        ('Render.inputs:cameraPrim', [Sdf.Path(camera)]),
        ('Render.inputs:width', width), ('Render.inputs:height', height),
    ]
    for name, kind, topic in [('Rgb', 'rgb', 'rgb'), ('Depth', 'depth', 'depth'),
                              ('Info', None, 'camera_info')]:
        helper = 'ROS2CameraHelper' if kind else 'ROS2CameraInfoHelper'
        nodes.append((name, f'{bridge}.{helper}'))
        connections.extend([('Render.outputs:execOut', f'{name}.inputs:execIn'),
                            ('Render.outputs:renderProductPath', f'{name}.inputs:renderProductPath')])
        settings.extend([(f'{name}.inputs:nodeNamespace', namespace),
                         (f'{name}.inputs:topicName', f'wrist_cam/{topic}'),
                         (f'{name}.inputs:frameId', 'd455_camera_optical_frame'),
                         (f'{name}.inputs:frameSkipCount', max(0, round(60. / rate) - 1))])
        if kind:
            settings.append((f'{name}.inputs:type', kind))
    og.Controller.edit({'graph_path': '/World/MobileManipulatorROS', 'evaluator_name': 'execution'}, {
        keys.CREATE_NODES: nodes, keys.CONNECT: connections, keys.SET_VALUES: settings,
    })


def run(args, inputs):
    from isaacsim import SimulationApp

    app = SimulationApp({'headless': args.headless})
    try:
        from isaacsim.core.api import World
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.core.prims import XFormPrim
        import numpy as np
        import omni.usd
        from pxr import Usd, UsdGeom, UsdPhysics

        enable_extension('isaacsim.ros2.bridge')
        app.update()
        env, asset, items, spawn, resolution, rate = inputs
        world = World(stage_units_in_meters=1., physics_dt=1. / 60., rendering_dt=1. / 60.)
        add_reference_to_stage(str(env), '/World/RepairShop')
        root = f'/World/{args.robot_id}'
        add_reference_to_stage(str(asset), root)
        for item, path in items:
            add_reference_to_stage(str(path), f'/World/Parts/{item}')
        app.update()
        stage = omni.usd.get_context().get_stage()
        robot = XFormPrim(root)
        x, y, yaw = spawn
        robot.set_world_poses(positions=np.array([[x, y, args.spawn_z]]),
                              orientations=np.array([[math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)]]))
        articulation, chassis, tcp, optical, camera = [
            f'{root}/{path.lstrip("/")}' if path else root
            for path in (args.articulation, args.chassis, args.tcp, args.optical, args.camera)
        ]
        for path in (articulation, chassis, tcp, optical, camera):
            if not stage.GetPrimAtPath(path).IsValid():
                raise ValueError(f'configure the matching USD prim path: {path}')
        for path, expected in [(chassis, 'chassis_link'), (tcp, 'gripper_center'),
                               (optical, 'd455_camera_optical_frame')]:
            if stage.GetPrimAtPath(path).GetName() != expected:
                raise ValueError(f'{path} must publish the common frame {expected}')
        if not stage.GetPrimAtPath(articulation).HasAPI(UsdPhysics.ArticulationRootAPI):
            raise ValueError(f'{articulation} must have ArticulationRootAPI')
        if not stage.GetPrimAtPath(camera).IsA(UsdGeom.Camera):
            raise ValueError(f'{camera} is not a render camera')
        joints = {prim.GetName() for prim in Usd.PrimRange(stage.GetPrimAtPath(root))
                  if prim.IsA(UsdPhysics.Joint)}
        missing = set(ARM + [GRIP] + WHEELS) - joints
        if missing:
            raise ValueError(f'USD is missing common joints: {sorted(missing)}')
        setup_graph(articulation, chassis, tcp, optical, camera, args.robot_id, resolution, rate)
        world.reset()
        world.play()
        while app.is_running():
            world.step(render=True)
    finally:
        app.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('team_config', type=Path)
    parser.add_argument('--robot-id', default='robot1')
    parser.add_argument('--shop-usd', type=Path)
    parser.add_argument('--robot-usd', type=Path)
    parser.add_argument('--articulation', default='chassis_link')
    parser.add_argument('--chassis', default='chassis_link')
    parser.add_argument('--tcp', default='gripper_center')
    parser.add_argument('--optical', default='d455_camera_optical_frame')
    parser.add_argument('--camera', default='d455_camera_optical_frame/D455RenderCamera')
    parser.add_argument('--spawn-z', type=float, default=.028)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--with-items', action='store_true',
                        help='reference team part assets at their authored USD transforms')
    parser.add_argument('--validate-paths', action='store_true')
    args = parser.parse_args()
    try:
        inputs = read_config(args.team_config, args, args.robot_id)
    except (FileNotFoundError, ValueError, KeyError) as error:
        parser.error(str(error))
    if args.validate_paths:
        print(f'{args.robot_id}: shop={inputs[0]} robot={inputs[1]} resolution={inputs[4]} rate={inputs[5]}')
    else:
        run(args, inputs)


if __name__ == '__main__':
    main()
