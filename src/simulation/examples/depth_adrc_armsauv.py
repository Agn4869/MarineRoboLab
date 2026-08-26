# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run the ArmsAUV depth ADRC through simulated sensor observations."""

import argparse
import math

from simulation.control.adrc_armsauv import DepthADRCControllerArmsAUV
from simulation.control.command_levels import DepthReference
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


def run(args):
    """Run one deterministic closed-loop depth-control scenario."""
    model = ArmsAUVLongitudinalModel()
    controller = DepthADRCControllerArmsAUV()
    sensors = ArmsAUVSensorModel(
        depth_std_m=args.depth_noise_m,
        pitch_std_rad=math.radians(args.pitch_noise_deg),
        pitch_rate_std_rad_s=math.radians(args.pitch_rate_noise_deg_s),
        seed=args.seed,
    )
    reference = DepthReference(desired_depth_m=args.target_depth_m)
    state = ArmsAUVLongitudinalState()
    command = None

    steps = int(round(args.duration_s / args.dt))
    for _ in range(steps):
        observation = sensors.sample(state)
        command = controller.update(reference, observation, args.dt)
        state = model.step(state, command, args.dt)

    diagnostics = controller.diagnostics
    print(f'target_depth_m={reference.desired_depth_m:.3f}')
    print(f'final_depth_m={state.depth_m:.3f}')
    print(f'final_pitch_deg={math.degrees(state.pitch_rad):.3f}')
    print(f'final_stern_deg={math.degrees(command.stern_angle_rad):.3f}')
    print(
        'estimated_disturbance_deg_s2='
        f'{diagnostics.estimated_disturbance_deg_s2:.3f}'
    )


def parser():
    """Build the small command-line interface for the example."""
    result = argparse.ArgumentParser()
    result.add_argument('--target-depth-m', type=float, default=3.0)
    result.add_argument('--duration-s', type=float, default=50.0)
    result.add_argument('--dt', type=float, default=0.05)
    result.add_argument('--depth-noise-m', type=float, default=0.01)
    result.add_argument('--pitch-noise-deg', type=float, default=0.2)
    result.add_argument(
        '--pitch-rate-noise-deg-s',
        type=float,
        default=0.1,
    )
    result.add_argument('--seed', type=int, default=7)
    return result


def main():
    """Parse arguments and run the example."""
    run(parser().parse_args())


if __name__ == '__main__':
    main()
