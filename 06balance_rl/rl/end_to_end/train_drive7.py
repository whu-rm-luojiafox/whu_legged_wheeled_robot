"""V7 rough-terrain PPO candidate. No preview selection at training time."""
import argparse
from unittest.mock import patch
import torch
import focus6
from train_drive6 import train


class SmoothDrive(focus6.FocusTask):
    def step(self, targets):
        delta = (targets - self.prev) * self.slew_scale
        previous = getattr(self, 'last_delta', torch.zeros_like(delta))
        # The first two commands after reset have no valid second difference.
        active = self.age >= 2
        jerk = (delta - previous).abs().clamp_max(.8)
        joint = jerk[:, [0, 2, 3, 5]].mean(1)
        wheel = jerk[:, [1, 4]].mean(1)
        reward, done, stats = super().step(targets)
        self.last_delta = torch.where(done[:, None], 0., delta)
        reward -= active * (.35 * joint + .12 * wheel)
        stats[:, 0] = reward
        return reward, done, stats


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--tag', default='rough7_a')
    p.add_argument('--iters', type=int, default=80)
    p.add_argument('--seed', type=int, default=71261)
    p.set_defaults(n=320, save=20, curriculum=1, lr=.00023, std=.14, focus=True,
                   clean_landing=True, stairs=True, init='runs/rough61_b/checkpoint_80.pt',
                   leg_second=.35, wheel_second=.12)
    with patch.object(focus6, 'FocusTask', SmoothDrive):
        train(p.parse_args())
