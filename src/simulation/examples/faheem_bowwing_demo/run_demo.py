# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Small standalone demo for the migrated Faheem/APOR bow-wing AUV model."""

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


SCENARIOS = (
    ('pitch-zigzag', 80.0, 'fig_01_pitch_zigzag.png'),
    ('yaw-zigzag', 80.0, 'fig_02_yaw_zigzag.png'),
)


def _summary(mode, time, history):
    pitch_deg = np.rad2deg(history[:, 4])
    heading_deg = np.rad2deg(history[:, 5])
    depth = history[:, 2]
    return {
        'mode': mode,
        'steps': len(time) - 1,
        'duration_s': float(time[-1]),
        'final_x_m': float(history[-1, 0]),
        'final_y_m': float(history[-1, 1]),
        'final_z_m': float(history[-1, 2]),
        'final_pitch_deg': float(pitch_deg[-1]),
        'final_heading_deg': float(heading_deg[-1]),
        'max_abs_pitch_deg': float(np.max(np.abs(pitch_deg))),
        'max_abs_heading_deg': float(np.max(np.abs(heading_deg))),
        'z_min_m': float(np.min(depth)),
        'z_max_m': float(np.max(depth)),
    }


def main():
    """Run both maneuvers and save plots and summary metrics."""
    from examples.bow_wing_auv_maneuvers import save_plot, simulate_maneuver
    from simulation.bow_wing_auv import BowWingAUVParameters

    output_dir = Path(__file__).resolve().parent / 'output'
    output_dir.mkdir(parents=True, exist_ok=True)
    log_lines = [
        'Faheem/APOR bow-wing AUV mini demo',
        'source_coefficients=bow_auv_coefficients_apor_published.mlx output.xml',
        'note=main.m comment blocks contain older/intermediate values; '
        'APOR corrections change selected coefficients.',
        '',
        'Selected default coefficients:',
    ]
    params = BowWingAUVParameters()
    for name in (
        'x_dot_u',
        'y_dot_v',
        'z_dot_w',
        'm_dot_q',
        'n_dot_r',
        'z_uuds',
        'm_uuds',
        'n_ur',
    ):
        log_lines.append(f'  {name}={getattr(params, name)}')
    log_lines.append('')

    for mode, duration_s, filename in SCENARIOS:
        time, history = simulate_maneuver(mode, duration_s, dt=0.1)
        figure_path = save_plot(
            time=time,
            history=history,
            mode=mode,
            output_path=output_dir / filename,
            show=False,
        )
        summary = _summary(mode, time, history)
        log_lines.append(f'Scenario: {mode}')
        for key, value in summary.items():
            log_lines.append(f'  {key}={value}')
        log_lines.append(f'  figure={figure_path}')
        log_lines.append('')

    log_path = output_dir / 'demo.log'
    log_path.write_text('\n'.join(log_lines), encoding='utf-8')
    print(f'wrote {log_path}')
    for _, _, filename in SCENARIOS:
        print(f'wrote {output_dir / filename}')


if __name__ == '__main__':
    main()
