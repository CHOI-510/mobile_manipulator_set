"""Shared robot and workcell definitions for Gazebo, MoveIt and MuJoCo."""
from pathlib import Path
import xml.etree.ElementTree as ET

ARM = [f'ur_{name}_joint' for name in
       ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')]
GRIP = 'gripper_finger_joint'
WHEELS = [f'{axle}_{side}_wheel' for side in ('left', 'right') for axle in ('front', 'rear')]
PADS = [f'gripper_{side}_inner_finger_pad' for side in ('left', 'right')]
PART_SIZE = (.04, .04, .08)
TABLE_SIZE = (.42, .46, .75)
# mid_mount_joint x (URDF). 협동3 Isaac front_arm USD (PR #29) 와 같은 값.
# 주차 위치(월드 원점)는 그대로 두고 작업대·부품·트레이를 같은 만큼 앞으로 옮겨 팔 기준 배치를 유지한다.
ARM_FORWARD = .25
TABLE_CENTER = (.96 + ARM_FORWARD, 0., TABLE_SIZE[2] / 2)
PART_CENTER = (.91 + ARM_FORWARD, 0., TABLE_SIZE[2] + PART_SIZE[2] / 2)
SPAWN = (-.6, 0., .028)
HOME = [0., -1.75, 2.08, -1.9, -1.57, 0.]
HOLD_S = 1.15
MIN_RISE = .055
SCHEMA = 'ridgeback.pick.v1'
CLOSE = .57
WHEEL_RADIUS = .0759
MECANUM_LEVER = .319 + .2755


def robot_tree(assets: Path):
    root = ET.parse(assets / 'ridgeback_ur10e_2f140.urdf').getroot()
    for mesh in root.iter('mesh'):
        mesh.set('filename', (assets / mesh.get('filename')).absolute().as_uri())
    # The archive's camera housing lives in USD. Use a D455-size collision and
    # visual proxy with the archive's URDF bracket and optical frame.
    camera = root.find("./link[@name='d455_mount_link']")
    for tag in ('visual', 'collision'):
        element = ET.SubElement(camera, tag)
        ET.SubElement(ET.SubElement(element, 'geometry'), 'box', size='.029 .124 .026')
    inertia = ET.SubElement(camera, 'inertial')
    ET.SubElement(inertia, 'mass', value='.116')
    ET.SubElement(inertia, 'inertia', ixx='.00016', ixy='0', ixz='0',
                  iyy='.00002', iyz='0', izz='.00016')
    # Give each contact patch a stable name in both engines.
    for pad in PADS:
        root.find(f"./link[@name='{pad}']/collision").set('name', pad)
    return root


def robot_description(assets, controllers, camera_sensor=False, mecanum=False, arm=True):
    root = robot_tree(assets)
    if not arm:
        pending = ['ur_base_link']
        while pending:
            link = pending.pop()
            for joint in root.findall('joint'):
                if joint.find('child').get('link') == link:
                    root.remove(joint)
                elif joint.find('parent').get('link') == link:
                    pending.append(joint.find('child').get('link'))
            root.remove(root.find(f"./link[@name='{link}']"))
    hardware = ET.SubElement(root, 'ros2_control', name='GazeboSystem', type='system')
    ET.SubElement(ET.SubElement(hardware, 'hardware'), 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    initial = dict(zip(ARM, HOME))
    for joint in root.findall('joint'):
        name = joint.get('name')
        if name not in WHEELS + ARM + [GRIP, 'front_rocker'] and joint.find('mimic') is None:
            continue
        entry = ET.SubElement(hardware, 'joint', name=name)
        if joint.find('mimic') is None and name != 'front_rocker':
            ET.SubElement(entry, 'command_interface', name='velocity' if name in WHEELS else 'position')
        position = ET.SubElement(entry, 'state_interface', name='position')
        if name in initial:
            ET.SubElement(position, 'param', name='initial_value').text = str(initial[name])
        ET.SubElement(entry, 'state_interface', name='velocity')

    for pad in PADS if arm else ():
        link = ET.SubElement(root, 'gazebo', reference=pad)
        for tag, value in [('mu1', '1.8'), ('mu2', '1.8'), ('kp', '100000'), ('kd', '8')]:
            ET.SubElement(link, tag).text = value
    if mecanum:
        # The roller-equivalent traction node supplies horizontal forces. Keep
        # cylinder collisions for vertical support and disable their traction.
        for wheel in WHEELS:
            link = ET.SubElement(root, 'gazebo', reference=f'{wheel}_link')
            ET.SubElement(link, 'mu1').text = '0'
            ET.SubElement(link, 'mu2').text = '0'

    plugin = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
                           filename='libgz_ros2_control-system.so',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(controllers)
    ET.SubElement(plugin, 'position_proportional_gain').text = '0.20'
    pose_plugin(ET.SubElement(root, 'gazebo'))

    if camera_sensor and arm:
        # Gazebo looks along +X; ROS optical looks along +Z.
        sensor = ET.SubElement(ET.SubElement(root, 'gazebo', reference='d455_mount_link'),
                               'sensor', name='d455_rgbd', type='rgbd_camera')
        ET.SubElement(sensor, 'pose').text = '0 0 .015 3.14159265359 -1.57079632679 0'
        ET.SubElement(sensor, 'topic').text = '/ridgeback/d455'
        ET.SubElement(sensor, 'gz_frame_id').text = 'd455_camera_optical_frame'
        ET.SubElement(sensor, 'update_rate').text = '15'
        camera = ET.SubElement(sensor, 'camera')
        ET.SubElement(camera, 'horizontal_fov').text = '1.5'
        image = ET.SubElement(camera, 'image')
        ET.SubElement(image, 'width').text = '640'
        ET.SubElement(image, 'height').text = '480'
        clip = ET.SubElement(camera, 'clip')
        ET.SubElement(clip, 'near').text = '.35'
        ET.SubElement(clip, 'far').text = '6'
    return ET.tostring(root, encoding='unicode')


def pose_plugin(parent):
    plugin = ET.SubElement(parent, 'plugin', filename='gz-sim-pose-publisher-system',
                           name='gz::sim::systems::PosePublisher')
    for name, value in [('publish_link_pose', 'false'), ('publish_model_pose', 'true'),
                        ('use_pose_vector_msg', 'true'), ('update_frequency', '100')]:
        ET.SubElement(plugin, name).text = value


def workcell(camera_sensor=False, mecanum=False):
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name='workcell')
    physics = ET.SubElement(world, 'physics', name='step', type='dart')
    ET.SubElement(physics, 'max_step_size').text = '.002'
    ET.SubElement(physics, 'real_time_factor').text = '1'
    for filename, name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('contact', 'Contact'),
                           ('sensors', 'Sensors')]:
        if name == 'Sensors' and not camera_sensor:
            continue
        system = ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                               name=f'gz::sim::systems::{name}')
        if name == 'Sensors':
            ET.SubElement(system, 'render_engine').text = 'ogre2'
    if mecanum:
        ET.SubElement(world, 'plugin', filename='gz-sim-apply-link-wrench-system',
                      name='gz::sim::systems::ApplyLinkWrench')
    sun = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(sun, 'pose').text = '0 0 5 0 0 0'
    ET.SubElement(sun, 'direction').text = '-.4 .2 -1'
    ET.SubElement(sun, 'diffuse').text = '.8 .8 .8 1'

    for name, center, size, color in [
        ('ground', (0, 0, -.05), (12, 12, .1), '.35 .35 .35 1'),
        ('bench', TABLE_CENTER, TABLE_SIZE, '.25 .36 .44 1'),
        ('part', PART_CENTER, PART_SIZE, '.95 .37 .08 1'),
    ]:
        model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(model, 'pose').text = ' '.join(map(str, (*center, 0, 0, 0)))
        ET.SubElement(model, 'static').text = 'true' if name != 'part' else 'false'
        link = ET.SubElement(model, 'link', name='link')
        for tag in ('visual', 'collision'):
            geom = ET.SubElement(link, tag, name=name)
            box = ET.SubElement(ET.SubElement(geom, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = ' '.join(map(str, size))
            if tag == 'visual':
                ET.SubElement(ET.SubElement(geom, 'material'), 'diffuse').text = color
            else:
                friction = ET.SubElement(ET.SubElement(ET.SubElement(geom, 'surface'), 'friction'), 'ode')
                ET.SubElement(friction, 'mu').text = '1.4'
                ET.SubElement(friction, 'mu2').text = '1.4'
        if name == 'part':
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'mass').text = '.04'
            inertia = ET.SubElement(inertial, 'inertia')
            for axis in ('ixx', 'iyy', 'izz'):
                ET.SubElement(inertia, axis).text = str(.04 * sum(PART_SIZE[i] ** 2 for i in range(3) if i != ('ixx', 'iyy', 'izz').index(axis)) / 12)
            sensor = ET.SubElement(link, 'sensor', name='part_contacts', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            contact = ET.SubElement(sensor, 'contact')
            ET.SubElement(contact, 'collision').text = 'part'
            ET.SubElement(contact, 'topic').text = '/ridgeback/part_contacts'
            pose_plugin(model)
        elif name == 'bench' and mecanum:
            sensor = ET.SubElement(link, 'sensor', name='bench_contacts', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            contact = ET.SubElement(sensor, 'contact')
            ET.SubElement(contact, 'collision').text = 'bench'
            ET.SubElement(contact, 'topic').text = '/ridgeback/bench_contacts'
    return ET.tostring(sdf, encoding='unicode')


def semantic(assets):
    robot = robot_tree(assets)
    srdf = ET.Element('robot', name=robot.get('name'))
    arm = ET.SubElement(srdf, 'group', name='arm')
    ET.SubElement(arm, 'chain', base_link='ur_base_link', tip_link='gripper_center')
    ET.SubElement(ET.SubElement(srdf, 'group', name='gripper'), 'joint', name=GRIP)
    # Rigidly connected and adjacent links are mechanically contiguous.
    links = {link.get('name'): link for link in robot.findall('link')}
    rigid = {name: name for name in links}

    def representative(name):
        while rigid[name] != name:
            name = rigid[name]
        return name

    joints = robot.findall('joint')
    for joint in joints:
        if joint.get('type') == 'fixed':
            rigid[representative(joint.find('child').get('link'))] = representative(joint.find('parent').get('link'))
    neighbors = {frozenset(representative(j.find(tag).get('link')) for tag in ('parent', 'child'))
                 for j in joints}
    collision_links = [name for name, link in links.items() if link.find('collision') is not None]
    for index, first in enumerate(collision_links):
        for second in collision_links[index + 1:]:
            pair = frozenset((representative(first), representative(second)))
            if (len(pair) == 1 or pair in neighbors
                    or (first.startswith('gripper_') and second.startswith('gripper_'))):
                ET.SubElement(srdf, 'disable_collisions', link1=first, link2=second, reason='Adjacent')
    return ET.tostring(srdf, encoding='unicode')
