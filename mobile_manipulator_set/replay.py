"""Replay Gazebo's accepted arm/gripper commands in the parked MuJoCo scene."""
import argparse
import hashlib
import json
import math
from pathlib import Path
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .model import ARM, GRIP, MIN_RISE, PADS, PART_SIZE, SCHEMA, TABLE_CENTER, TABLE_SIZE, robot_tree


def default_assets():
    source = Path(__file__).resolve().parents[1] / 'assets'
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_path

    return get_package_share_path('mobile_manipulator_set') / 'assets'


def values(sequence):
    return ' '.join(str(float(value)) for value in sequence)


def origin(element):
    transform = element.find('origin')
    source = transform.attrib if transform is not None else {}
    quat = np.empty(4)
    mujoco.mju_euler2Quat(quat, np.fromstring(source.get('rpy', '0 0 0'), sep=' '), 'XYZ')
    return {'pos': source.get('xyz', '0 0 0'), 'quat': values(quat)}


def body_pose(xyzw):
    return dict(pos=values(xyzw[:3]), quat=values([xyzw[6], *xyzw[3:6]]))


def box(parent, name, center, size, color, **kwargs):
    return ET.SubElement(parent, 'geom', name=name, type='box', pos=values(center),
                         size=values(np.asarray(size) / 2.), rgba=color, **kwargs)


def scene(assets, command):
    robot = robot_tree(assets)
    mjcf = ET.Element('mujoco', model='Ridgeback parked pick')
    ET.SubElement(mjcf, 'compiler', angle='radian', autolimits='true', balanceinertia='true')
    ET.SubElement(mjcf, 'option', timestep='.001', integrator='implicitfast', iterations='80')
    default = ET.SubElement(mjcf, 'default')
    ET.SubElement(default, 'geom', solref='.006 1', condim='4')
    asset = ET.SubElement(mjcf, 'asset')
    world = ET.SubElement(mjcf, 'worldbody')
    ET.SubElement(world, 'light', pos='0 0 4')
    box(world, 'ground', (0, 0, -.05), (12, 12, .1), '.35 .35 .35 1')
    box(world, 'bench', TABLE_CENTER, TABLE_SIZE, '.25 .36 .44 1')
    part = ET.SubElement(world, 'body', name='part', **body_pose(command['part_pose_xyzw']))
    ET.SubElement(part, 'freejoint', name='part_joint')
    box(part, 'part', (0, 0, 0), PART_SIZE, '.95 .37 .08 1', mass='.04', friction='1.4 .02 .002')
    chassis = ET.SubElement(world, 'body', name='chassis_link', **body_pose(command['base_pose_xyzw']))
    equality = ET.SubElement(mjcf, 'equality')
    motors = ET.SubElement(mjcf, 'actuator')
    mesh_names = {}
    links = {link.get('name'): link for link in robot.findall('link')}
    children = {}
    for joint in robot.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(joint)

    def add_link(body, name):
        body.set('gravcomp', '1')
        link = links[name]
        inertial = link.find('inertial')
        if inertial is not None:
            attrs = origin(inertial)
            inertia = inertial.find('inertia').attrib
            matrix = np.array([
                [float(inertia[a]) for a in row] for row in
                (('ixx', 'ixy', 'ixz'), ('ixy', 'iyy', 'iyz'), ('ixz', 'iyz', 'izz'))])
            transform = np.empty(9)
            mujoco.mju_quat2Mat(transform, np.fromstring(attrs.pop('quat'), sep=' '))
            rotation = transform.reshape(3, 3)
            matrix = rotation @ matrix @ rotation.T
            entries = [matrix[i, j] for i, j in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))]
            ET.SubElement(body, 'inertial', **attrs, mass=inertial.find('mass').get('value'),
                          fullinertia=values(entries))

        for index, collision in enumerate(link.findall('collision')):
            geometry = list(collision.find('geometry'))[0]
            attrs = origin(collision)
            if geometry.tag == 'mesh':
                key = (geometry.get('filename'), geometry.get('scale', '1 1 1'))
                if key not in mesh_names:
                    mesh_names[key] = f'mesh_{len(mesh_names)}'
                    ET.SubElement(asset, 'mesh', name=mesh_names[key],
                                  file=unquote(urlparse(key[0]).path), scale=key[1])
                attrs['mesh'] = mesh_names[key]
            elif geometry.tag == 'box':
                attrs['size'] = values(np.fromstring(geometry.get('size'), sep=' ') / 2.)
            elif geometry.tag == 'cylinder':
                attrs['size'] = values([float(geometry.get('radius')), float(geometry.get('length')) / 2.])
            elif geometry.tag == 'sphere':
                attrs['size'] = geometry.get('radius')
            else:
                raise ValueError(f'unsupported collision type {geometry.tag} on {name}')
            pad = name in PADS
            ET.SubElement(body, 'geom', name=collision.get('name', f'{name}_{index}') if pad else f'{name}_{index}',
                          type=geometry.tag, **attrs, contype='2', conaffinity='1', mass='0',
                          rgba='.12 .12 .13 1' if pad else '.40 .52 .61 1',
                          friction='1.8 .03 .003' if pad else '.8 .01 .001')

        for joint in children.get(name, []):
            joint_name = joint.get('name')
            child = joint.find('child').get('link')
            child_body = ET.SubElement(body, 'body', name=child, **origin(joint))
            mimic = joint.find('mimic')
            if joint_name in ARM + [GRIP] or mimic is not None:
                limits = joint.find('limit')
                ET.SubElement(child_body, 'joint', name=joint_name, type='hinge',
                              axis=joint.find('axis').get('xyz'), damping='1.4' if joint_name in ARM else '.06',
                              armature='.08' if joint_name in ARM else '.001',
                              range=f"{limits.get('lower')} {limits.get('upper')}")
                if mimic is not None:
                    offset = mimic.get('offset', '0')
                    multiplier = mimic.get('multiplier', '1')
                    ET.SubElement(equality, 'joint', joint1=joint_name, joint2=mimic.get('joint'),
                                  polycoef=f'{offset} {multiplier} 0 0 0', solref='.003 1')
                else:
                    torque = float(limits.get('effort')) if joint_name in ARM else 12.
                    ET.SubElement(motors, 'position', name=joint_name, joint=joint_name,
                                  kp='3000' if joint_name in ARM else '75',
                                  kv='45' if joint_name in ARM else '2.0',
                                  forcerange=values([-torque, torque]))
            add_link(child_body, child)

    add_link(chassis, 'chassis_link')
    return ET.tostring(mjcf, encoding='unicode')


def load_command(path):
    raw = path.read_bytes()
    command = json.loads(raw)
    if command.get('schema') != SCHEMA or command.get('complete') is not True:
        raise ValueError('expected a complete Ridgeback trajectory from record_pick')
    if [p.get('name') for p in command['phases']] != ['approach', 'close', 'lift']:
        raise ValueError('expected approach, close and lift in order')
    previous_end = 0.
    for phase, names in zip(command['phases'], (ARM, [GRIP], ARM)):
        points = phase['points']
        times = [point['time_s'] for point in points]
        if (set(phase['joint_names']) != set(names) or len(phase['joint_names']) != len(names)
                or len(times) < 2 or times[0] != 0. or any(b <= a for a, b in zip(times, times[1:]))
                or not math.isfinite(phase['start_s']) or phase['start_s'] < previous_end
                or not all(math.isfinite(t) for t in times)):
            raise ValueError(f'invalid {phase["name"]} trajectory')
        previous_end = phase['start_s'] + times[-1]
        for point in points:
            for field in ('positions_rad', 'velocities_rad_s', 'accelerations_rad_s2'):
                expected = (len(names),) if field == 'positions_rad' else (0, len(names))
                entries = point[field]
                if len(entries) not in expected or not all(math.isfinite(value) for value in entries):
                    raise ValueError(f'invalid {field} in {phase["name"]}')
    if (not math.isfinite(command['hold_start_s']) or command['hold_start_s'] < previous_end
            or not math.isfinite(command['hold_duration_s']) or command['hold_duration_s'] < 1.):
        raise ValueError('invalid hold window')
    return command, hashlib.sha256(raw).hexdigest()


class Curve:
    """Use the same linear, cubic or quintic waypoint spline as JointTrajectoryController."""

    def __init__(self, phase):
        self.times = np.array([point['time_s'] for point in phase['points']])
        self.last = np.array(phase['points'][-1]['positions_rad'])
        self.coefficients = []
        for i, (left, right) in enumerate(zip(phase['points'], phase['points'][1:])):
            dt = self.times[i + 1] - self.times[i]
            start, end = (np.asarray(point['positions_rad']) for point in (left, right))
            if not left['velocities_rad_s'] or not right['velocities_rad_s']:
                self.coefficients.append([start, end - start])
                continue
            left_v, right_v = (np.asarray(point['velocities_rad_s']) * dt for point in (left, right))
            delta = end - start - left_v
            if not left['accelerations_rad_s2'] or not right['accelerations_rad_s2']:
                self.coefficients.append([start, left_v, 3*delta - right_v + left_v,
                                          -2*delta + right_v - left_v])
                continue
            a, b = (np.asarray(point['accelerations_rad_s2']) * (.5 * dt**2) for point in (left, right))
            d, v, acc = delta - a, right_v - left_v - 2*a, b - a
            self.coefficients.append([start, left_v, a, 10*d - 4*v + acc,
                                      -15*d + 7*v - 2*acc, 6*d - 3*v + acc])

    def at(self, time_s):
        index = np.searchsorted(self.times, time_s, side='right') - 1
        if index >= len(self.coefficients):
            return self.last
        t = (time_s - self.times[index]) / (self.times[index + 1] - self.times[index])
        return np.polynomial.polynomial.polyval(t, self.coefficients[index])


class Replay:
    """Expose reset, step, observations and bounded timing correction for a later policy."""

    def __init__(self, assets, command):
        self.command = command
        self.model = mujoco.MjModel.from_xml_string(scene(assets, command))
        self.data = mujoco.MjData(self.model)
        self.curves = [(phase, Curve(phase)) for phase in command['phases']]
        self.part_id = self.model.body('part').id
        self.part_geom = self.model.geom('part').id
        self.pad_geoms = {self.model.geom(name).id for name in PADS}
        self.reset()

    @property
    def correction_time_s(self):
        approach, curve = self.curves[0]
        return approach['start_s'] + curve.times[-1]

    @property
    def close_shift_limits_s(self):
        approach, close, lift = self.curves
        early = close[0]['start_s'] - approach[0]['start_s'] - approach[1].times[-1]
        late = lift[0]['start_s'] - close[0]['start_s'] - close[1].times[-1]
        # Leave one physics tick between phases after quantizing the clock.
        return (-min(.15, max(0., early - self.model.opt.timestep)),
                min(.15, max(0., late - self.model.opt.timestep)))

    def set_close_shift(self, seconds):
        low, high = self.close_shift_limits_s
        first_close = self.curves[1][0]['start_s'] + min(seconds, self.close_shift_s)
        if not low <= seconds <= high or self.data.time >= first_close:
            raise ValueError('close correction must fit between phases and be set before closing')
        self.close_shift_s = seconds

    def reset(self, part_offset=(0., 0., 0.)):
        offset = np.asarray(part_offset, dtype=float)
        if offset.shape != (3,) or not np.isfinite(offset).all():
            raise ValueError('part offset must be a finite XYZ vector')
        mujoco.mj_resetData(self.model, self.data)
        self.close_shift_s = 0.
        for name, position in self.command['initial_positions_rad'].items():
            self.data.joint(name).qpos[0] = position
            self.data.actuator(name).ctrl[0] = position
        grip = self.command['initial_positions_rad'][GRIP]
        for joint, coefficients in zip(self.model.eq_obj1id, self.model.eq_data):
            self.data.qpos[self.model.jnt_qposadr[joint]] = coefficients[0] + grip * coefficients[1]
        self.data.joint('part_joint').qpos[:3] += offset
        mujoco.mj_forward(self.model, self.data)
        self.initial_height = self.data.xpos[self.part_id, 2]
        return self.observation()

    def observation(self):
        return np.concatenate((
            [self.data.joint(name).qpos[0] for name in ARM + [GRIP]],
            [self.data.joint(name).qvel[0] for name in ARM + [GRIP]],
            self.data.xpos[self.part_id] - self.data.xpos[self.model.body('gripper_center').id],
        ))

    def bilateral(self):
        touching = set()
        other = False
        for contact in self.data.contact:
            a, b = contact.geom1, contact.geom2
            if self.part_geom in (a, b):
                peer = b if a == self.part_geom else a
                if peer in self.pad_geoms:
                    touching.add(peer)
                if peer in (self.model.geom('bench').id, self.model.geom('ground').id):
                    other = True
        return touching == self.pad_geoms and not other

    def step(self):
        for phase, curve in self.curves:
            start = phase['start_s'] + (self.close_shift_s if phase['name'] == 'close' else 0.)
            if self.data.time >= start:
                for name, position in zip(phase['joint_names'], curve.at(self.data.time - start)):
                    self.data.actuator(name).ctrl[0] = position
        mujoco.mj_step(self.model, self.data)

    def advance_to_correction(self):
        while self.data.time < self.correction_time_s:
            self.step()
        return self.observation()

    def run(self, viewer=None):
        hold = self.command['hold_start_s']
        end = hold + self.command['hold_duration_s']
        height, bilateral, count = math.inf, True, 0
        lifted, dropped = False, False
        unexpected = set()
        while self.data.time < end:
            self.step()
            rise = self.data.xpos[self.part_id, 2] - self.initial_height
            lifted |= rise >= MIN_RISE
            dropped |= lifted and rise < .02
            for contact in self.data.contact:
                a, b = contact.geom1, contact.geom2
                if self.part_geom in (a, b):
                    peer = b if a == self.part_geom else a
                    name = self.model.geom(peer).name
                    if peer not in self.pad_geoms and name != 'bench' and not name.startswith('gripper_'):
                        unexpected.add(name)
            if viewer is not None and round(self.data.time / self.model.opt.timestep) % 16 == 0:
                if not viewer.is_running():
                    raise RuntimeError('viewer closed before the replay completed')
                viewer.sync()
            if self.data.time >= hold:
                height = min(height, rise)
                bilateral = bilateral and self.bilateral()
                count += 1
        return {'hold_min_rise_m': float(height), 'bilateral_during_hold': bilateral,
                'hold_samples': count, 'grasp_success': bool(bilateral and height >= MIN_RISE and count),
                'unexpected_part_contact_geoms': sorted(unexpected), 'part_dropped': bool(dropped),
                'simulation_duration_s': float(self.data.time)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('--assets', type=Path)
    parser.add_argument('--episodes', type=int, default=1)
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    if args.episodes < 1:
        parser.error('--episodes must be positive')
    command, digest = load_command(args.trajectory)
    replay = Replay(args.assets or default_assets(), command)
    results = []
    if args.viewer:
        from mujoco.viewer import launch_passive

        with launch_passive(replay.model, replay.data) as viewer:
            viewer.cam.lookat[:] = [.45, 0., .75]
            viewer.cam.distance = 2.6
            viewer.cam.elevation = -22.
            for _ in range(args.episodes):
                replay.reset()
                results.append(replay.run(viewer))
    else:
        for _ in range(args.episodes):
            replay.reset()
            results.append(replay.run())
    report = {'simulator': 'MuJoCo', 'trajectory_sha256': digest, 'episodes': results}
    payload = json.dumps(report, indent=2, allow_nan=False)
    if args.report:
        args.report.write_text(payload + '\n', encoding='utf-8')
    print(payload)
    return 0 if all(result['grasp_success'] for result in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
