"""Seeded, one-decision Gymnasium environment for closing-time correction."""
import argparse
import json
from pathlib import Path
import time

import gymnasium as gym
import numpy as np

from .replay import Replay, default_assets, load_command


class ClosingEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, assets, command, xy_error_m=.008):
        super().__init__()
        if not np.isfinite(xy_error_m) or xy_error_m < 0:
            raise ValueError('xy_error_m must be finite and nonnegative')
        self.xy_error_m = xy_error_m
        self.replay = Replay(assets, command)
        self.action_space = gym.spaces.Box(-1., 1., shape=(1,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(17,), dtype=np.float64)
        self.ready = False

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.offset = self.np_random.uniform(-self.xy_error_m, self.xy_error_m, size=2)
        self.replay.reset((*self.offset, 0.))
        observation = self.replay.advance_to_correction()
        self.ready = True
        return observation, {'part_offset_m': [*self.offset.tolist(), 0.]}

    def step(self, action):
        if not self.ready:
            raise RuntimeError('reset before taking a closing decision')
        action = np.asarray(action, dtype=np.float32)
        if not self.action_space.contains(action):
            raise ValueError('action must be a finite normalized scalar in [-1, 1]')
        low, high = self.replay.close_shift_limits_s
        value = float(action[0])
        shift = value * (high if value >= 0. else -low)
        self.replay.set_close_shift(shift)
        result = self.replay.run()
        self.ready = False
        reward = float(result['grasp_success']) - .05 * abs(value)
        return self.replay.observation(), reward, True, False, {**result, 'close_shift_s': shift}


def evaluate(assets, command, digest, seeds, xy_error_m):
    reference = Replay(assets, command)
    expected = reference.run()
    zero_offset = ClosingEnv(assets, command, xy_error_m=0.)
    zero_offset.reset(seed=0)
    _, _, _, _, zero_result = zero_offset.step([0.])
    matched = expected == {key: zero_result[key] for key in expected}
    if not matched:
        raise RuntimeError('zero action on the nominal scene diverged from the reference replay')
    env = ClosingEnv(assets, command, xy_error_m)
    rows = []
    for seed in seeds:
        for name in ('baseline', 'offset_heuristic'):
            start = time.monotonic()
            observation, context = env.reset(seed=seed)
            # Approach is mostly vertical. Closing later can help when the part is
            # below the TCP. Horizontal separation scales this simple prior.
            action = 0. if name == 'baseline' else float(np.clip(
                (-observation[-1] - .003) / .012
                + np.linalg.norm(observation[-3:-1]) / .025, -1., 1.))
            _, reward, _, _, result = env.step([action])
            rows.append({'seed': seed, 'policy': name, **context, **result, 'action': action,
                         'reward': reward, 'wall_duration_s': time.monotonic() - start})
    rates = {name: sum(row['grasp_success'] for row in rows if row['policy'] == name) / len(seeds)
             for name in ('baseline', 'offset_heuristic')}
    return {'trajectory_sha256': digest, 'zero_action_matches_reference': matched,
            'reference': expected, 'success_rate': rates, 'episodes': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', type=Path)
    parser.add_argument('--assets', type=Path, default=default_assets())
    parser.add_argument('--seed', type=int, default=100)
    parser.add_argument('--episodes', type=int, default=8)
    parser.add_argument('--xy-error-m', type=float, default=.008)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    if args.episodes < 1 or args.seed < 0:
        parser.error('episodes must be positive and seed nonnegative')
    command, digest = load_command(args.trajectory)
    result = evaluate(args.assets, command, digest, range(args.seed, args.seed + args.episodes),
                      args.xy_error_m)
    payload = json.dumps(result, indent=2, allow_nan=False)
    if args.report:
        args.report.write_text(payload + '\n', encoding='utf-8')
    print(payload)


if __name__ == '__main__':
    main()
