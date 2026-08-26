# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run Faheem/APOR bow-wing AUV maneuvering examples."""

import argparse
from pathlib import Path

import numpy as np

from simulation.bow_wing_auv import (
    BowWingAUVCommand,
    BowWingAUVModel,
    BowWingAUVState,
)


def _fixed_turn_command(speed_m_s, rudder_deg):
    return BowWingAUVCommand(
        surge_m_s=speed_m_s,
        rudder_angle_rad=np.deg2rad(rudder_deg),
    )


def simulate_maneuver(mode, duration_s, dt):
    """Return ``time`` and state history for one named maneuver."""
    if duration_s <= 0.0:
        raise ValueError('duration_s must be positive')
    if dt <= 0.0:
        raise ValueError('dt must be positive')

    model = BowWingAUVModel()
    step_count = int(round(duration_s / dt))
    time = np.arange(step_count + 1, dtype=float) * dt
    history = np.empty((step_count + 1, 12), dtype=float)

    if mode == 'pitch-zigzag':
        speed = 2.8 * 0.514
        state = BowWingAUVState(surge_m_s=speed)
        stern_deg = 10.0
        command = BowWingAUVCommand(
            surge_m_s=speed,
            stern_plane_angle_rad=np.deg2rad(stern_deg),
        )
    elif mode == 'yaw-zigzag':
        speed = 2.6 * 0.5144
        state = BowWingAUVState(z_m=20.0, surge_m_s=speed)
        rudder_deg = 20.0
        command = _fixed_turn_command(speed, rudder_deg)
    elif mode == 'turn':
        speed = 2.4 * 0.514
        state = BowWingAUVState(z_m=20.0, surge_m_s=speed)
        command = _fixed_turn_command(speed, -25.0)
    elif mode == 'spiral':
        speed = 1.0 * 0.5144
        state = BowWingAUVState(z_m=70.0, surge_m_s=speed)
        command = BowWingAUVCommand(
            surge_m_s=speed,
            rudder_angle_rad=np.deg2rad(-25.0),
            stern_plane_angle_rad=np.deg2rad(10.0),
        )
    else:
        raise ValueError(f'unknown maneuver mode: {mode}')

    history[0] = state.as_array()

    for index in range(1, step_count + 1):
        if mode == 'pitch-zigzag':
            pitch_deg = np.rad2deg(state.pitch_rad)
            if pitch_deg < -10.0:
                stern_deg = 10.0
            elif pitch_deg > 10.0:
                stern_deg = -10.0
            command = BowWingAUVCommand(
                surge_m_s=command.surge_m_s,
                stern_plane_angle_rad=np.deg2rad(stern_deg),
            )
        elif mode == 'yaw-zigzag':
            heading_deg = np.rad2deg(state.heading_rad)
            rudder_deg = np.rad2deg(command.rudder_angle_rad)
            if rudder_deg > 0.0 and heading_deg >= 20.0:
                rudder_deg = -20.0
            elif rudder_deg < 0.0 and heading_deg <= -20.0:
                rudder_deg = 20.0
            command = _fixed_turn_command(command.surge_m_s, rudder_deg)

        state = model.step(state, command, dt)
        history[index] = state.as_array()

    return time, history


def save_plot(time, history, mode, output_path, show):
    """Save a compact maneuver plot."""
    try:
        import matplotlib.pyplot as plt
    except ModuleNotFoundError as error:
        raise RuntimeError(
            'Matplotlib is not installed. Run: '
            'sudo apt install python3-matplotlib'
        ) from error

    figure, axes = plt.subplots(2, 2, figsize=(11, 8))

    axes[0, 0].plot(history[:, 0], history[:, 1])
    axes[0, 0].set_xlabel('x [m]')
    axes[0, 0].set_ylabel('y [m]')
    axes[0, 0].set_title('Horizontal track')
    axes[0, 0].axis('equal')
    axes[0, 0].grid(True)

    axes[0, 1].plot(history[:, 0], history[:, 2])
    axes[0, 1].set_xlabel('x [m]')
    axes[0, 1].set_ylabel('z [m]')
    axes[0, 1].set_title('Vertical track')
    axes[0, 1].invert_yaxis()
    axes[0, 1].grid(True)

    axes[1, 0].plot(time, np.rad2deg(history[:, 4]), label='pitch')
    axes[1, 0].plot(time, np.rad2deg(history[:, 5]), label='heading')
    axes[1, 0].set_xlabel('time [s]')
    axes[1, 0].set_ylabel('angle [deg]')
    axes[1, 0].set_title('Attitude')
    axes[1, 0].grid(True)
    axes[1, 0].legend()

    axes[1, 1].plot(time, history[:, 7], label='sway')
    axes[1, 1].plot(time, history[:, 8], label='heave')
    axes[1, 1].plot(time, np.rad2deg(history[:, 10]), label='pitch rate')
    axes[1, 1].plot(time, np.rad2deg(history[:, 11]), label='yaw rate')
    axes[1, 1].set_xlabel('time [s]')
    axes[1, 1].set_title('Velocity response')
    axes[1, 1].grid(True)
    axes[1, 1].legend()

    figure.suptitle(f'Bow-wing AUV {mode}')
    figure.tight_layout()
    output = Path(output_path).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    if show:
        plt.show()
    else:
        plt.close(figure)
    return output


def parse_arguments():
    """Parse command-line options."""
    parser = argparse.ArgumentParser(
        description='Run a migrated Faheem/APOR bow-wing AUV maneuver.',
    )
    parser.add_argument(
        'mode',
        choices=('pitch-zigzag', 'yaw-zigzag', 'turn', 'spiral'),
    )
    parser.add_argument('--duration', type=float, default=100.0)
    parser.add_argument('--dt', type=float, default=0.1)
    parser.add_argument('--output', default='bow_wing_auv_maneuver.png')
    parser.add_argument('--no-plot', action='store_true')
    parser.add_argument('--show', action='store_true')
    return parser.parse_args()


def main():
    """Run the selected maneuver and print the final state."""
    args = parse_arguments()
    time, history = simulate_maneuver(args.mode, args.duration, args.dt)
    final = history[-1]
    print(f'simulated steps: {len(time) - 1}')
    print(
        'final [x, y, z, pitch deg, heading deg]: '
        f'[{final[0]:.3f}, {final[1]:.3f}, {final[2]:.3f}, '
        f'{np.rad2deg(final[4]):.3f}, {np.rad2deg(final[5]):.3f}]'
    )
    if not args.no_plot:
        output = save_plot(
            time=time,
            history=history,
            mode=args.mode,
            output_path=args.output,
            show=args.show,
        )
        print(f'plot saved to: {output}')


if __name__ == '__main__':
    main()
