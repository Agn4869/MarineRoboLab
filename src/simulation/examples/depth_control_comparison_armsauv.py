# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Compare PID and three ADRC depth controllers and export trajectories."""

import argparse
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt

from simulation.control.adrc_armsauv import (
    ADRCConfigArmsAUV,
    DepthADRCControllerArmsAUV,
    DepthADRCSigmoidControllerArmsAUV,
    DepthADRCSMCControllerArmsAUV,
)
from simulation.control.depth_pid_armsauv import DepthPIDControllerArmsAUV
from simulation.diagnostics.depth_control_armsauv import (
    depth_control_metrics_armsauv,
    simulate_depth_controller_armsauv,
)
from simulation.sensors.armsauv import ArmsAUVSensorModel


COLORS = {
    'PID': '#7A7A7A',
    'ADRC': '#2F6B9A',
    'ADRC-S': '#C07A2D',
    'ADRC-SMC': '#4F8A6B',
}


def controllers(pid=None, adrc=None):
    """Return fresh controllers with their concise display names."""
    return {
        'PID': DepthPIDControllerArmsAUV(**(pid or {})),
        'ADRC': DepthADRCControllerArmsAUV(adrc),
        'ADRC-S': DepthADRCSigmoidControllerArmsAUV(adrc),
        'ADRC-SMC': DepthADRCSMCControllerArmsAUV(adrc),
    }


def sensor_model(seed):
    """Return the common reproducible simulated sensor configuration."""
    return ArmsAUVSensorModel(
        depth_std_m=0.01,
        pitch_std_rad=math.radians(0.2),
        pitch_rate_std_rad_s=math.radians(0.1),
        seed=seed,
    )


def run_comparison(target_depth_m=3.0, duration_s=50.0, dt=0.05,
                   *, pid=None, adrc=None, seed=7):
    """Run every controller with matching noise statistics and seed."""
    return [
        simulate_depth_controller_armsauv(
            name,
            controller,
            target_depth_m=target_depth_m,
            duration_s=duration_s,
            dt=dt,
            sensor_model=sensor_model(seed=seed),
        )
        for name, controller in controllers(pid, adrc).items()
    ]


def configure_style():
    """Apply a compact publication-style matplotlib theme."""
    mpl.rcParams.update(
        {
            'font.family': 'sans-serif',
            'font.sans-serif': ['DejaVu Sans', 'Arial', 'sans-serif'],
            'font.size': 8,
            'axes.spines.top': False,
            'axes.spines.right': False,
            'axes.linewidth': 0.8,
            'legend.frameon': False,
            'svg.fonttype': 'none',
            'pdf.fonttype': 42,
        }
    )


def plot_trajectories(trajectories, output_stem):
    """Export depth, pitch, stern, and ESO evidence as one figure."""
    configure_style()
    figure, axes = plt.subplots(2, 2, figsize=(8.0, 5.6), sharex=True)
    depth_axis, pitch_axis, stern_axis, observer_axis = axes.flat

    for trajectory in trajectories:
        color = COLORS[trajectory.name]
        depth_axis.plot(
            trajectory.time_s,
            trajectory.depth_m,
            color=color,
            linewidth=1.5,
            label=trajectory.name,
        )
        pitch_axis.plot(
            trajectory.time_s,
            [math.degrees(value) for value in trajectory.pitch_rad],
            color=color,
            linewidth=1.2,
        )
        stern_axis.plot(
            trajectory.time_s,
            [math.degrees(value) for value in trajectory.stern_angle_rad],
            color=color,
            linewidth=1.0,
        )
        if trajectory.name != 'PID':
            observer_axis.plot(
                trajectory.time_s,
                trajectory.estimated_disturbance_deg_s2,
                color=color,
                linewidth=1.0,
            )

    depth_axis.plot(
        trajectories[0].time_s,
        trajectories[0].target_depth_m,
        color='black',
        linestyle='--',
        linewidth=1.0,
        label='Reference',
    )
    depth_axis.set_ylabel('Depth (m, positive down)')
    pitch_axis.set_ylabel('Pitch (deg)')
    stern_axis.set_ylabel('Stern angle (deg)')
    observer_axis.set_ylabel('ESO disturbance (deg/s²)')
    stern_axis.set_xlabel('Time (s)')
    observer_axis.set_xlabel('Time (s)')
    depth_axis.legend(ncol=3, loc='lower right')

    labels = ('a', 'b', 'c', 'd')
    titles = (
        'Depth tracking',
        'Vehicle pitch',
        'Actuator command',
        'ADRC disturbance estimate',
    )
    for axis, label, title in zip(axes.flat, labels, titles):
        axis.text(
            -0.12,
            1.03,
            label,
            transform=axis.transAxes,
            fontsize=10,
            fontweight='bold',
        )
        axis.set_title(title, loc='left', fontsize=9)
        axis.grid(alpha=0.18, linewidth=0.5)

    figure.tight_layout()
    output_stem.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_stem.with_suffix('.png'), dpi=240)
    figure.savefig(output_stem.with_suffix('.svg'))
    figure.savefig(output_stem.with_suffix('.pdf'))
    plt.close(figure)


def write_metrics(trajectories, path):
    """Write one reviewable CSV row per controller."""
    rows = []
    for trajectory in trajectories:
        row = {'controller': trajectory.name}
        row.update(depth_control_metrics_armsauv(trajectory))
        rows.append(row)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    return rows


def main():
    """Run the comparison, print metrics, and export figure files."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--target-depth-m', type=float, default=3.0)
    parser.add_argument('--duration-s', type=float, default=50.0)
    parser.add_argument('--dt', type=float, default=0.05)
    parser.add_argument(
        '--output-dir',
        type=Path,
        default=Path('results/armsauv_depth_control'),
    )
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--pid-kp', type=float, default=0.12)
    parser.add_argument('--pid-ki', type=float, default=0.)
    parser.add_argument('--pid-kd', type=float, default=0.08)
    parser.add_argument('--adrc-lookahead', type=float, default=3.)
    args = parser.parse_args()
    pid = dict(kp=args.pid_kp, ki=args.pid_ki, kd=args.pid_kd)
    adrc = ADRCConfigArmsAUV(depth_lookahead_m=args.adrc_lookahead)

    trajectories = run_comparison(
        target_depth_m=args.target_depth_m,
        duration_s=args.duration_s,
        dt=args.dt, pid=pid, adrc=adrc, seed=args.seed,
    )
    rows = write_metrics(
        trajectories,
        args.output_dir / 'depth_controller_metrics_armsauv.csv',
    )
    settings = dict(pid=pid, adrc=asdict(adrc), seed=args.seed, dt=args.dt,
                    target_depth_m=args.target_depth_m, duration_s=args.duration_s)
    (args.output_dir / 'controllers.json').write_text(
        json.dumps(settings, indent=2, allow_nan=False), encoding='utf-8')
    plot_trajectories(
        trajectories,
        args.output_dir / 'depth_controller_comparison_armsauv',
    )
    for row in rows:
        print(row)


if __name__ == '__main__':
    main()
