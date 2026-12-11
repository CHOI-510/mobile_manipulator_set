"""Exercise one team action sequence or restart the simulator for repeated trials."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from repair_common import names
from repair_interfaces.action import MoveTo, PickPlace
from repair_interfaces.srv import Detect
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


EXPECTED = {
    'normal': 'success', 'detect_failure': 'detect_failed', 'grasp_failure': 'grasp_failed',
    'parking_timeout': 'timeout', 'cancel': 'canceled',
}


class ScenarioClient(Node):
    def __init__(self, robot):
        super().__init__('testbed_scenario')
        self.robot = robot
        self.move = ActionClient(self, MoveTo, names.ns(robot, names.MOVE_TO))
        self.arm = ActionClient(self, PickPlace, names.ns(robot, names.PICK_PLACE))
        self.detect = self.create_client(Detect, names.DETECT)
        self.events = []
        self.create_subscription(String, names.ns(robot, 'testbed_status'), self.on_status,
                                 QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_status(self, msg):
        self.events.append(json.loads(msg.data))

    def wait(self, condition, seconds):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                return False
            rclpy.spin_once(self, timeout_sec=.025)
        return True

    def action(self, client, goal, cancel=False):
        if not client.wait_for_server(timeout_sec=30.):
            return {'code': 'action_unavailable'}
        sending = client.send_goal_async(goal)
        if not self.wait(sending.done, 10.):
            return {'code': 'goal_response_timeout'}
        handle = sending.result()
        if not handle.accepted:
            return {'code': 'goal_rejected'}
        goal_id = bytes(handle.goal_id.uuid).hex()
        complete = handle.get_result_async()
        if cancel:
            self.wait(lambda: complete.done() or any(
                event['goal_id'] == goal_id and event['stage'] == 'precision_parking'
                for event in self.events), 10.)
            self.wait(complete.done, .8)
            canceled = handle.cancel_goal_async()
            self.wait(canceled.done, 5.)
        if not self.wait(complete.done, 240.):
            stopping = handle.cancel_goal_async()
            self.wait(stopping.done, 5.)
            return {'code': 'client_timeout'}
        outcome = complete.result()

        def final_event():
            return next((event for event in reversed(self.events)
                         if event['goal_id'] == goal_id and event['stage'] == 'finished'), None)

        self.wait(final_event, 2.)
        event = final_event() or {'code': 'missing_status'}
        return {**event, 'action_status': outcome.status, 'action_success': outcome.result.success}

    def run(self, scenario, mode, vision):
        start = time.monotonic()
        results = {}
        code = 'success'
        if mode != 'arm':
            results['move'] = self.action(self.move, MoveTo.Goal(x=0., y=0., yaw=0.),
                                          cancel=scenario == 'cancel')
            code = results['move']['code']
            if code == 'success' and not results['move'].get('drive_stopped'):
                code = 'stop_unverified'
            if scenario in ('parking_timeout', 'cancel') and code in ('timeout', 'canceled'):
                if not results['move'].get('drive_stopped') or results['move'].get('pre_stop_displacement_m', 0) < .02:
                    code = 'stop_unverified'
        if mode != 'drive' and code == 'success':
            if vision == 'rgbd' and scenario != 'detect_failure':
                survey = self.create_client(Trigger, names.ns(self.robot, 'testbed_survey'))
                if survey.wait_for_service(timeout_sec=10.):
                    surveying = survey.call_async(Trigger.Request())
                    if self.wait(surveying.done, 135.):
                        results['survey'] = {'success': surveying.result().success,
                                             'detail': surveying.result().message}
                if not results.get('survey', {}).get('success'):
                    code = 'survey_failed'
        if mode != 'drive' and code == 'success':
            request = Detect.Request(robot_id=self.robot, item=names.PART_A)
            pose = None
            if self.detect.wait_for_service(timeout_sec=20.):
                end = time.monotonic() + (1. if scenario == 'detect_failure' else 15.)
                while time.monotonic() < end:
                    detection = self.detect.call_async(request)
                    if self.wait(detection.done, 2.) and detection.result().success:
                        pose = detection.result().pose
                        break
                    self.wait(lambda: False, .2)
            if pose is None:
                code = 'detect_failed'
            else:
                results['detect_frame'] = pose.header.frame_id
                position, rotation = pose.pose.position, pose.pose.orientation
                results['detect_pose_xyzw'] = [position.x, position.y, position.z,
                                               rotation.x, rotation.y, rotation.z, rotation.w]
                results['pick'] = self.action(self.arm, PickPlace.Goal(
                    mode=PickPlace.Goal.PICK, item=names.PART_A, pose=pose))
                code = results['pick']['code']
                if code == 'success':
                    results['place'] = self.action(self.arm, PickPlace.Goal(
                        mode=PickPlace.Goal.PLACE, item=names.PART_A, preset='tray'))
                    code = results['place']['code']

        expected = EXPECTED[scenario]
        move = results.get('move', {})
        arm = results.get('place', results.get('pick', {}))
        status = move.get('action_status')
        matched = code == expected and (
            (code != 'canceled' or status == GoalStatus.STATUS_CANCELED)
            and (code != 'timeout' or status == GoalStatus.STATUS_ABORTED))
        return {'scenario': scenario, 'mode': mode, 'expected_result': expected, 'result': code,
                'passed': matched, 'wall_duration_s': time.monotonic() - start,
                'parking_error_m': move.get('parking_error_m'), 'drive_stopped': move.get('drive_stopped'),
                'unexpected_part_contact_pairs': arm.get('unexpected_part_contact_pairs'),
                'robot_bench_contact_pairs': max((event.get('robot_bench_contact_pairs', 0)
                                                  for event in self.events), default=0),
                'part_dropped': arm.get('part_dropped'), 'steps': results, 'progress': self.events}


def client(args, ros_args):
    rclpy.init(args=ros_args)
    node = ScenarioClient(args.robot_id)
    try:
        result = node.run(args.scenario, args.mode, args.vision)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    payload = json.dumps(result, indent=2, allow_nan=False)
    if args.report:
        args.report.write_text(payload + '\n', encoding='utf-8')
    print(payload)
    return 0 if result['passed'] else 1


def launch_trial(args, trial, seed, scenario, domain):
    trial.mkdir()
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'testbed_{domain}_{seed}_{scenario}',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_HOME=str(trial.resolve() / 'ros_home'),
               ROS_LOG_DIR=str(trial.resolve() / 'ros_log'))
    for key in ('CYCLONEDDS_URI', 'ROS_STATIC_PEERS'):
        env.pop(key, None)
    launch = ['ros2', 'launch', 'mobile_manipulator_set', 'testbed.launch.py',
              f'scenario:={scenario}', f'nav2:={str(args.nav2).lower()}',
              f'vision:={args.vision}', f'gz_flags:={args.gz_flags} --seed {seed}', f'robot_id:={args.robot_id}']
    report = trial / 'result.json'
    with (trial / 'launch.log').open('w') as log, (trial / 'client.log').open('w') as client_log:
        process = subprocess.Popen(launch, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        worker = None
        try:
            ready = time.monotonic() + 60.
            while time.monotonic() < ready and process.poll() is None:
                output = (trial / 'launch.log').read_text(errors='replace')
                if 'You can start planning now' in output and (not args.nav2 or 'Managed nodes are active' in output):
                    worker = subprocess.Popen(
                        ['ros2', 'run', 'mobile_manipulator_set', 'testbed_scenarios', 'client',
                         '--robot-id', args.robot_id, '--scenario', scenario, '--vision', args.vision,
                         '--report', str(report)],
                        env=env, stdout=client_log, stderr=subprocess.STDOUT, start_new_session=True)
                    worker.wait(timeout=590)
                    break
                time.sleep(.25)
        except subprocess.TimeoutExpired:
            pass
        finally:
            for child in (worker, process):
                if child is None:
                    continue
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:
                        child.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL)
                        child.wait()
                try:
                    os.killpg(child.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
    return (json.loads(report.read_bytes()) if report.is_file()
            else {'scenario': scenario, 'result': 'no_report', 'passed': False})


def repeat(args):
    args.output.mkdir(parents=True, exist_ok=False)
    cases = [args.scenario] if args.scenario != 'all' else list(EXPECTED)
    rows = []
    for repeat_index in range(args.repeats):
        for case_index, scenario in enumerate(cases):
            seed = args.seed + repeat_index
            trial = args.output / f'{seed}-{scenario}'
            trial.mkdir()
            attempts = []
            for attempt in range(2):
                domain = (args.domain + 2 * (repeat_index * len(cases) + case_index) + attempt) % 233
                attempt_dir = trial / f'attempt-{attempt + 1}'
                result = launch_trial(args, attempt_dir, seed, scenario, domain)
                attempts.append({'directory': attempt_dir.name, 'ros_domain': domain, 'result': result['result']})
                if result.get('passed', False):
                    break
            row = {'seed': seed, 'attempts': attempts, **result}
            (trial / 'result.json').write_text(json.dumps(row, indent=2, allow_nan=False) + '\n')
            rows.append(row)
            print(f'{trial.name}: {result["result"]}', flush=True)

    normal = [row for row in rows if row['scenario'] == 'normal']
    summary = {'vision': args.vision, 'nav2': args.nav2, 'scenarios': rows,
               'normal_success_rate': (sum(row['passed'] for row in normal) / len(normal)) if normal else None,
               'expected_outcome_rate': sum(row['passed'] for row in rows) / len(rows)}
    if args.learning_report:
        summary['mujoco_paired_policy_evaluation'] = json.loads(args.learning_report.read_bytes())
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    return 0 if all(row['passed'] for row in rows) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='entry', required=True)
    run_client = modes.add_parser('client')
    run_client.add_argument('--robot-id', default='robot1')
    run_client.add_argument('--mode', default='integrated', choices=['integrated', 'drive', 'arm'])
    run_client.add_argument('--scenario', default='normal', choices=EXPECTED)
    run_client.add_argument('--vision', default='ground_truth', choices=['ground_truth', 'rgbd'])
    run_client.add_argument('--report', type=Path)
    repeated = modes.add_parser('repeat')
    repeated.add_argument('output', type=Path)
    repeated.add_argument('--repeats', type=int, default=1)
    repeated.add_argument('--seed', type=int, default=100)
    repeated.add_argument('--domain', type=int, default=118)
    repeated.add_argument('--robot-id', default='robot1')
    repeated.add_argument('--scenario', default='all', choices=['all', *EXPECTED])
    repeated.add_argument('--vision', default='ground_truth', choices=['ground_truth', 'rgbd'])
    repeated.add_argument('--nav2', action='store_true')
    repeated.add_argument('--gz-flags', default='-s')
    repeated.add_argument('--learning-report', type=Path)
    args, ros_args = parser.parse_known_args()
    if args.entry == 'client':
        return client(args, ros_args)
    if ros_args or args.repeats < 1 or args.seed < 0 or not 0 <= args.domain <= 232:
        parser.error('repeat requires positive repeats, nonnegative seed and ROS domain 0–232')
    return repeat(args)


if __name__ == '__main__':
    sys.exit(main())
