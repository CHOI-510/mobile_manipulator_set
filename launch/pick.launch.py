import atexit
from pathlib import Path
from tempfile import TemporaryDirectory
import yaml

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mobile_manipulator_set.model import (
    ARM, GRIP, MECANUM_LEVER, SPAWN, WHEELS, WHEEL_RADIUS, robot_description, semantic, workcell,
)


def setup(context):
    package = get_package_share_path('mobile_manipulator_set')
    camera = LaunchConfiguration('camera').perform(context) == 'true'
    mecanum = LaunchConfiguration('drive').perform(context) == 'mecanum'
    arm = LaunchConfiguration('arm').perform(context) == 'true'
    parked = LaunchConfiguration('parked').perform(context) == 'true'
    if camera and not arm:
        raise ValueError('the wrist camera requires arm:=true')
    world_dir = TemporaryDirectory(prefix='ridgeback-world-', dir='/tmp')
    atexit.register(world_dir.cleanup)
    # Gazebo Harmonic cannot decode URI-escaped spaces in asset paths.
    temporary = Path(world_dir.name)
    assets = temporary / 'assets'
    assets.symlink_to(package / 'assets', target_is_directory=True)
    controller_path = package / 'config/controllers.yaml'
    if mecanum or not arm:
        config = yaml.safe_load(controller_path.read_text())
        manager = config['controller_manager']['ros__parameters']
        if mecanum:
            manager['drive_controller']['type'] = 'mecanum_drive_controller/MecanumDriveController'
            config['drive_controller']['ros__parameters'] = {
                'use_sim_time': True, 'reference_timeout': .3, 'base_frame_id': 'chassis_link',
                'odom_frame_id': 'odom', 'tf_frame_prefix_enable': False,
                'kinematics': {'wheels_radius': WHEEL_RADIUS,
                               'sum_of_robot_center_projection_on_X_Y_axis': MECANUM_LEVER},
                **{f'{name}_command_joint_name': name for name in WHEELS},
            }
        if not arm:
            for controller in ('arm_controller', 'gripper_controller'):
                del config[controller]
                del manager[controller]
        controller_path = temporary / 'controllers.yaml'
        controller_path.write_text(yaml.safe_dump(config), encoding='utf-8')
    robot = robot_description(assets, controller_path, camera, mecanum, arm)
    world_path = temporary / 'workcell.sdf'
    world_path.write_text(workcell(camera, mecanum), encoding='utf-8')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path('ros_gz_sim') / 'launch/gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [LaunchConfiguration('gz_flags'), f' -r "{world_path}"'],
            'on_exit_shutdown': 'true',
        }.items())
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           parameters=[{'robot_description': robot, 'use_sim_time': True}])
    clock_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='workcell_clock_bridge',
                        arguments=['/world/workcell/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                        remappings=[('/world/workcell/clock', '/testbed/gazebo_clock')])
    sim_clock = Node(package='mobile_manipulator_set', executable='workcell_clock', output='screen')
    topics = [
        '/model/ridgeback/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/part/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/ridgeback/part_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
    ]
    if camera:
        topics.extend([
            '/ridgeback/d455/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ridgeback/d455/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ridgeback/d455/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])
    if mecanum:
        topics.extend([
            '/world/workcell/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
            '/ridgeback/bench_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        ])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=topics)
    spawn = Node(package='ros_gz_sim', executable='create', arguments=[
        '-world', 'workcell', '-name', 'ridgeback', '-topic', '/robot_description',
        '-x', str(0. if parked else SPAWN[0]), '-y', str(SPAWN[1]), '-z', str(SPAWN[2])])
    controller_names = ['joint_state_broadcaster', 'drive_controller']
    if arm:
        controller_names.extend(['arm_controller', 'gripper_controller'])
    controller_args = ['--controller-ros-args', '--remap /drive_controller/tf_odometry:=/tf'] if mecanum else []
    controllers = Node(package='controller_manager', executable='spawner', arguments=[
        *controller_names, '--controller-manager-timeout', '45', '--switch-timeout', '15', *controller_args])
    controller_parameters = {}
    for name, joints in [('arm_controller', ARM), ('gripper_controller', [GRIP])]:
        controller_parameters[name] = dict(type='FollowJointTrajectory',
                                          action_ns='follow_joint_trajectory', joints=joints,
                                          default=True)
    controller_parameters['controller_names'] = ['arm_controller', 'gripper_controller']
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot,
            'robot_description_semantic': semantic(assets),
            'robot_description_kinematics': {'arm': {
                'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
                'kinematics_solver_timeout': .15,
            }},
            'robot_description_planning': {'joint_limits': {
                name: {'has_acceleration_limits': True, 'max_acceleration': 1.0}
                for name in ARM + [GRIP]}},
            'planning_pipelines': ['ompl'],
            'default_planning_pipeline': 'ompl',
            'ompl': {
                'planning_plugins': ['ompl_interface/OMPLPlanner'],
                'request_adapters': [
                    'default_planning_request_adapters/ResolveConstraintFrames',
                    'default_planning_request_adapters/ValidateWorkspaceBounds',
                    'default_planning_request_adapters/CheckStartStateBounds',
                    'default_planning_request_adapters/CheckStartStateCollision',
                ],
                'response_adapters': [
                    'default_planning_response_adapters/AddTimeOptimalParameterization',
                    'default_planning_response_adapters/ValidateSolution',
                ],
                'planner_configs': {'RRTConnect': {'type': 'geometric::RRTConnect'}},
                'arm': {'planner_configs': ['RRTConnect'], 'longest_valid_segment_fraction': .001},
            },
            'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager': controller_parameters,
            'publish_robot_description_semantic': True,
            'publish_planning_scene': True,
        }])
    after_controllers = [move_group] if arm else []
    if mecanum:
        after_controllers.append(Node(package='mobile_manipulator_set', executable='mecanum_traction',
                                      parameters=[{'use_sim_time': True}], output='screen'))
    return [
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=lambda event, ctx:
            [controllers] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Spawn failed'))])),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=lambda event, ctx:
            after_controllers if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Controller setup failed'))])),
        gz_sim, clock_bridge, bridge, sim_clock, state_publisher, spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gz_flags', default_value='-s', description='Use -v 3 for Gazebo GUI'),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false'],
                              description='Enable simulated D455 RGB-D rendering and topics'),
        DeclareLaunchArgument('drive', default_value='diff', choices=['diff', 'mecanum']),
        DeclareLaunchArgument('arm', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('parked', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
