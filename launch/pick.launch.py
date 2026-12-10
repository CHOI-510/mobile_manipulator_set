from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mobile_manipulator_set.model import ARM, GRIP, SPAWN, robot_description, semantic, workcell


def setup(context):
    package = get_package_share_path('mobile_manipulator_set')
    camera = LaunchConfiguration('camera').perform(context) == 'true'
    world_dir = TemporaryDirectory(prefix='ridgeback-world-', dir='/tmp')
    # Gazebo Harmonic cannot decode URI-escaped spaces in asset paths.
    temporary = Path(world_dir.name)
    assets = temporary / 'assets'
    assets.symlink_to(package / 'assets', target_is_directory=True)
    robot = robot_description(assets, package / 'config/controllers.yaml', camera)
    world_path = temporary / 'workcell.sdf'
    world_path.write_text(workcell(camera), encoding='utf-8')

    def cleanup(_event, _context):
        world_dir.cleanup()
        return []

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(get_package_share_path('ros_gz_sim') / 'launch/gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [LaunchConfiguration('gz_flags'), f' -r "{world_path}"'],
            'on_exit_shutdown': 'true',
        }.items())
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           parameters=[{'robot_description': robot, 'use_sim_time': True}])
    topics = [
        '/world/workcell/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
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
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=topics,
                  remappings=[('/world/workcell/clock', '/clock')])
    spawn = Node(package='ros_gz_sim', executable='create', arguments=[
        '-world', 'workcell', '-name', 'ridgeback', '-topic', '/robot_description',
        '-x', str(SPAWN[0]), '-y', str(SPAWN[1]), '-z', str(SPAWN[2])])
    controllers = Node(package='controller_manager', executable='spawner', arguments=[
        'joint_state_broadcaster', 'drive_controller', 'arm_controller', 'gripper_controller',
        '--controller-manager-timeout', '45'])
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
                'arm': {'planner_configs': ['RRTConnect'], 'longest_valid_segment_fraction': .004},
            },
            'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager': controller_parameters,
            'publish_robot_description_semantic': True,
            'publish_planning_scene': True,
        }])
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=lambda event, ctx:
            [controllers] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Spawn failed'))])),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=lambda event, ctx:
            [move_group] if event.returncode == 0 else [EmitEvent(event=Shutdown(reason='Controller setup failed'))])),
        gz_sim, bridge, state_publisher, spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gz_flags', default_value='-s', description='Use -v 3 for Gazebo GUI'),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false'],
                              description='Enable simulated D455 RGB-D rendering and topics'),
        OpaqueFunction(function=setup),
    ])
