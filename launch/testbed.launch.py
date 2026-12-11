"""Single-robot Gazebo workcell and the team ROS contracts."""
from tempfile import TemporaryDirectory
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mobile_manipulator_set.model import SPAWN, TABLE_CENTER, TABLE_SIZE


def build_map(path):
    size, resolution, origin = 100, .04, -2.
    rows = []
    for row in reversed(range(size)):
        y = origin + (row + .5) * resolution
        pixels = []
        for col in range(size):
            x = origin + (col + .5) * resolution
            bench = (abs(x - TABLE_CENTER[0]) <= TABLE_SIZE[0] / 2
                     and abs(y - TABLE_CENTER[1]) <= TABLE_SIZE[1] / 2)
            pixels.append('0' if bench or min(row, col, size - row - 1, size - col - 1) == 0 else '254')
        rows.append(' '.join(pixels))
    (path / 'workcell.pgm').write_text(f'P2\n{size} {size}\n255\n' + '\n'.join(rows) + '\n')
    config = path / 'map.yaml'
    config.write_text(f'image: workcell.pgm\nresolution: {resolution}\norigin: [{origin}, {origin}, 0.0]\n'
                      'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return config


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    package = get_package_share_path('mobile_manipulator_set')
    mode, scenario, backend = arg('mode'), arg('scenario'), arg('vision')
    nav2 = arg('nav2') == 'true'
    arm = mode != 'drive'
    camera = arm and (arg('camera') == 'true' or backend == 'rgbd')
    if nav2 and mode == 'arm':
        raise ValueError('Nav2 requires drive or integrated mode')
    scene = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package / 'launch/pick.launch.py')),
                                     launch_arguments={
                                         'arm': str(arm).lower(), 'camera': str(camera).lower(),
                                         'drive': 'diff' if mode == 'arm' else 'mecanum',
                                         'parked': 'true' if mode == 'arm' else 'false',
                                         'gz_flags': arg('gz_flags'),
                                     }.items())
    result = [scene, Node(package='mobile_manipulator_set', executable='testbed_adapter', output='screen',
                          parameters=[{'use_sim_time': True, 'mode': mode, 'scenario': scenario,
                                       'robot_id': arg('robot_id'), 'vision_backend': backend, 'nav2': nav2,
                                       'drive_timeout_s': 3. if scenario == 'parking_timeout' else 75.}])]
    if nav2:
        temporary = TemporaryDirectory(prefix='ridgeback-nav-', dir='/tmp')
        map_path = build_map(Path(temporary.name))

        def cleanup(_event, _context):
            temporary.cleanup()
            return []

        params = [str(package / 'config/nav2.yaml'), {'use_sim_time': True}]
        nodes = [('nav2_map_server', 'map_server'), ('nav2_planner', 'planner_server'),
                 ('nav2_controller', 'controller_server'), ('nav2_bt_navigator', 'bt_navigator')]
        result.extend([
            RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--x', str(SPAWN[0]), '--frame-id', 'map', '--child-frame-id', 'odom']),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 parameters=[{'use_sim_time': True, 'autostart': True,
                              'node_names': [name for _, name in nodes]}], output='screen'),
        ])
        for pkg, name in nodes:
            extra = {'map_server': {'yaml_filename': str(map_path)},
                     'bt_navigator': {'default_nav_to_pose_bt_xml':
                                      str(package / 'config/navigate_workcell.xml')}}
            remaps = [('cmd_vel', '/testbed/nav_cmd_vel')] if name == 'controller_server' else []
            result.append(Node(package=pkg, executable=name, output='screen', remappings=remaps,
                               parameters=[*params, extra.get(name, {})]))
    return result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='integrated', choices=['integrated', 'arm', 'drive']),
        DeclareLaunchArgument('scenario', default_value='normal',
                              choices=['normal', 'detect_failure', 'grasp_failure', 'parking_timeout', 'cancel']),
        DeclareLaunchArgument('vision', default_value='ground_truth', choices=['ground_truth', 'rgbd']),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('nav2', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('robot_id', default_value='robot1'),
        DeclareLaunchArgument('gz_flags', default_value='-s'),
        OpaqueFunction(function=setup),
    ])
