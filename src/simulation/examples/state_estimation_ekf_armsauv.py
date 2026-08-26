# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Run fixed-depth and depth-profile ArmsAUV EKF demonstrations."""

import argparse
import csv
import math
from pathlib import Path

import numpy as np

from simulation.control.adrc_armsauv import DepthADRCControllerArmsAUV
from simulation.control.command_levels import DepthReference
from simulation.dynamics.armsauv_longitudinal import (
    ArmsAUVLongitudinalModel,
    ArmsAUVLongitudinalState,
)
from simulation.estimation.ekf_armsauv import (
    ExtendedKalmanFilterArmsAUV,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


def target_depth_at(scenario, time_s, duration_s, fixed_depth_m):
    """Return the fixed target or the current multi-stage mission target."""
    if scenario == 'fixed':
        return fixed_depth_m
    if time_s < duration_s / 3.0:
        return 3.0
    if time_s < 2.0 * duration_s / 3.0:
        return 1.0
    return 4.0


def write_trajectory(rows, path):
    """Write a reviewable trajectory without adding a plotting dependency."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def write_plot(rows, path, scenario):
    """Plot depth tracking, hidden-state estimates, and stern command."""
    import matplotlib as mpl

    mpl.use('Agg')
    import matplotlib.pyplot as plt

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    time_s = np.asarray([row['time_s'] for row in rows])

    figure, axes = plt.subplots(4, 1, figsize=(9.0, 9.5), sharex=True)
    depth_axis, surge_axis, heave_axis, stern_axis = axes
    depth_axis.plot(
        time_s,
        [row['target_depth_m'] for row in rows],
        color='#202020',
        linestyle='--',
        linewidth=1.2,
        label='Target',
    )
    depth_axis.plot(
        time_s,
        [row['depth_m'] for row in rows],
        color='#246B8E',
        linewidth=1.6,
        label='Truth',
    )
    depth_axis.plot(
        time_s,
        [row['estimated_depth_m'] for row in rows],
        color='#D27A32',
        linewidth=1.0,
        label='EKF',
    )
    depth_axis.set_ylabel('Depth (m)')
    depth_axis.invert_yaxis()
    depth_axis.legend(ncol=3, loc='best')

    surge_axis.plot(
        time_s,
        [row['surge_m_s'] for row in rows],
        color='#246B8E',
        linewidth=1.5,
        label='Truth',
    )
    surge_axis.plot(
        time_s,
        [row['estimated_surge_m_s'] for row in rows],
        color='#D27A32',
        linewidth=1.0,
        label='EKF',
    )
    surge_axis.set_ylabel('Surge (m/s)')

    heave_axis.plot(
        time_s,
        [row['heave_m_s'] for row in rows],
        color='#246B8E',
        linewidth=1.5,
        label='Truth',
    )
    heave_axis.plot(
        time_s,
        [row['estimated_heave_m_s'] for row in rows],
        color='#D27A32',
        linewidth=1.0,
        label='EKF',
    )
    heave_axis.set_ylabel('Heave (m/s)')

    stern_axis.plot(
        time_s,
        [math.degrees(row['stern_angle_rad']) for row in rows],
        color='#4D7F52',
        linewidth=1.0,
    )
    stern_axis.set_ylabel('Stern (deg)')
    stern_axis.set_xlabel('Time (s)')

    for axis in axes:
        axis.grid(alpha=0.22, linewidth=0.6)
        axis.spines['top'].set_visible(False)
        axis.spines['right'].set_visible(False)
    figure.suptitle(f'ArmsAUV EKF depth demo: {scenario}')
    figure.tight_layout()
    figure.savefig(path, dpi=180, bbox_inches='tight')
    plt.close(figure)


def run(args):
    """Run one sensor-EKF-controller-plant loop and return its metrics."""
    duration_s = args.duration_s
    if duration_s is None:
        duration_s = 45.0 if args.scenario == 'fixed' else 120.0
    if duration_s <= 0.0 or args.dt <= 0.0:
        raise ValueError('duration_s and dt must be positive')
    if args.fixed_depth_m < 0.0:
        raise ValueError('fixed_depth_m must be non-negative')
    if args.print_period_s <= 0.0:
        raise ValueError('print_period_s must be positive')
    if not 0.0 <= args.burn_in_s < duration_s:
        raise ValueError('burn_in_s must be in [0, duration_s)')

    model = ArmsAUVLongitudinalModel()
    controller = DepthADRCControllerArmsAUV()
    sensors = ArmsAUVSensorModel(
        depth_std_m=0.02,
        pitch_std_rad=math.radians(0.35),
        pitch_rate_std_rad_s=math.radians(0.25),
        seed=args.seed,
    )
    truth = ArmsAUVLongitudinalState(
        depth_m=0.5,
        surge_m_s=0.4,
    )
    estimator = ExtendedKalmanFilterArmsAUV()
    estimator.reset(
        sensors.sample(truth),
        # Deliberately wrong hidden-state guesses make convergence visible.
        surge_m_s=0.05,
        heave_m_s=0.0,
    )

    rows = []
    hidden_state_errors = []
    tracking_errors = []
    steps = int(round(duration_s / args.dt))
    print_interval = max(1, int(round(args.print_period_s / args.dt)))
    print(
        'time_s target_m depth_m est_depth_m true_u est_u '
        'true_w est_w stern_deg'
    )
    for step_index in range(steps + 1):
        time_s = step_index * args.dt
        target_depth_m = target_depth_at(
            args.scenario,
            time_s,
            duration_s,
            args.fixed_depth_m,
        )
        observation = sensors.sample(truth)
        estimate = estimator.correct(observation)
        reference = DepthReference(desired_depth_m=target_depth_m)
        command = controller.update(reference, observation, args.dt)

        row = {
            'time_s': time_s,
            'target_depth_m': target_depth_m,
            'depth_m': truth.depth_m,
            'estimated_depth_m': estimate.depth_m,
            'surge_m_s': truth.surge_m_s,
            'estimated_surge_m_s': estimate.surge_m_s,
            'heave_m_s': truth.heave_m_s,
            'estimated_heave_m_s': estimate.heave_m_s,
            'pitch_rad': truth.pitch_rad,
            'estimated_pitch_rad': estimate.pitch_rad,
            'stern_angle_rad': command.stern_angle_rad,
        }
        rows.append(row)
        tracking_errors.append(target_depth_m - truth.depth_m)
        if time_s >= args.burn_in_s:
            hidden_state_errors.append(
                [
                    estimate.surge_m_s - truth.surge_m_s,
                    estimate.heave_m_s - truth.heave_m_s,
                ]
            )

        if step_index % print_interval == 0 or step_index == steps:
            print(
                f'{time_s:6.2f} {target_depth_m:8.3f} '
                f'{truth.depth_m:7.3f} {estimate.depth_m:11.3f} '
                f'{truth.surge_m_s:6.3f} {estimate.surge_m_s:6.3f} '
                f'{truth.heave_m_s:7.3f} {estimate.heave_m_s:7.3f} '
                f'{math.degrees(command.stern_angle_rad):9.3f}'
            )
        if step_index == steps:
            break

        # Predict with exactly the command applied to the simulated vehicle.
        truth = model.step(truth, command, args.dt)
        estimator.predict(command, args.dt)

    hidden_rmse = np.sqrt(
        np.mean(np.asarray(hidden_state_errors) ** 2, axis=0)
    )
    tracking_rmse = math.sqrt(
        float(np.mean(np.asarray(tracking_errors) ** 2))
    )
    metrics = {
        'scenario': args.scenario,
        'tracking_rmse_m': tracking_rmse,
        'final_tracking_error_m': tracking_errors[-1],
        'surge_rmse_m_s': float(hidden_rmse[0]),
        'heave_rmse_m_s': float(hidden_rmse[1]),
    }
    for name, value in metrics.items():
        if isinstance(value, float):
            print(f'{name}={value:.6f}')
        else:
            print(f'{name}={value}')

    if args.output_csv is not None:
        write_trajectory(rows, args.output_csv)
        print(f'output_csv={Path(args.output_csv).resolve()}')
    if args.output_plot is not None:
        write_plot(rows, args.output_plot, args.scenario)
        print(f'output_plot={Path(args.output_plot).resolve()}')
    return metrics


def parser():
    """Build the command-line interface for both depth scenarios."""
    result = argparse.ArgumentParser(
        description='Run an ArmsAUV depth-control and five-state EKF demo.',
    )
    result.add_argument(
        '--scenario',
        choices=('fixed', 'profile'),
        default='fixed',
    )
    result.add_argument('--fixed-depth-m', type=float, default=3.0)
    result.add_argument('--duration-s', type=float)
    result.add_argument('--dt', type=float, default=0.05)
    result.add_argument('--burn-in-s', type=float, default=8.0)
    result.add_argument('--print-period-s', type=float, default=2.0)
    result.add_argument('--seed', type=int, default=7)
    result.add_argument('--output-csv', type=Path)
    result.add_argument('--output-plot', type=Path)
    return result


def main():
    """Parse arguments and run the selected demonstration."""
    run(parser().parse_args())


if __name__ == '__main__':
    main()
