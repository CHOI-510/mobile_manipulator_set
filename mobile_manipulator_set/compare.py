"""Compare a Gazebo result and a MuJoCo replay of exactly the same trajectory."""
import argparse
import hashlib
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('gazebo', type=Path)
    parser.add_argument('mujoco', type=Path)
    args = parser.parse_args()
    digest = hashlib.sha256(args.trajectory.read_bytes()).hexdigest()
    gazebo = json.loads(args.gazebo.read_bytes())
    mujoco = json.loads(args.mujoco.read_bytes())
    episodes = mujoco['episodes']
    matched = gazebo.get('trajectory_sha256') == mujoco.get('trajectory_sha256') == digest
    report = {
        'trajectory_sha256': digest, 'matching_input': matched,
        'gazebo_min_rise_m': gazebo['hold_min_rise_m'],
        'gazebo_bilateral': gazebo['bilateral_during_hold'],
        'mujoco_min_rise_m': min(row['hold_min_rise_m'] for row in episodes),
        'mujoco_all_bilateral': all(row['bilateral_during_hold'] for row in episodes),
        'mujoco_successes': sum(row['grasp_success'] for row in episodes),
        'mujoco_episodes': len(episodes),
    }
    print(json.dumps(report, indent=2))
    return 0 if matched and gazebo['grasp_success'] and all(row['grasp_success'] for row in episodes) else 1


if __name__ == '__main__':
    raise SystemExit(main())
