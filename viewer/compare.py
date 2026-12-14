"""Generate a portable, offline S175 comparison from the existing example."""
import argparse
import json
import sys
import webbrowser
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parent / 'src' / 'simulation'
sys.path[:0] = [str(PACKAGE), str(PACKAGE / 'examples')]
import s175_path_following as demo  # noqa: E402


def simulate(path, mode, current):
    """Run the same S175 scenario for both browser views."""
    return demo.simulate_path_following(
        path, pwm_us=demo.TUNED_S175_PWM_US,
        kp=demo.TUNED_S175_HEADING_KP, ki=demo.TUNED_S175_HEADING_KI,
        kd=demo.TUNED_S175_HEADING_KD,
        rudder_limit_deg=demo.TUNED_S175_RUDDER_LIMIT_DEG,
        lookahead_distance_m=demo.TUNED_S175_LOOKAHEAD_M,
        initial_surge_m_s=0.4, duration_s=240, dt=0.05,
        guidance_mode=mode, current_speed_m_s=current,
        compass_noise_enabled=False)


def compare(current=0.2):
    """Keep both trials deterministic and use every sample for RMS."""
    path = demo.default_waypoints()
    data = dict(path=[[p.east_m, p.north_m] for p in path], current=current, runs=[])
    for mode in ('los', 'alos'):
        result = simulate(path, mode, current)
        error = result['cross_track_error_m']
        north, east, _ = result['pose_ned'].T
        rows = np.column_stack((result['time_s'], east, north, error))
        data['runs'].append(dict(
            mode=mode.upper(), finished=bool(result['finished']),
            rms=float(np.sqrt(np.mean(error**2))),
            rows=rows.round(5).tolist()))
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--current', type=float, default=0.2, help='current in m/s')
    parser.add_argument('--no-browser', action='store_true')
    args = parser.parse_args()
    if not np.isfinite(args.current) or args.current < 0:
        parser.error('expected a finite non-negative current')
    output = HERE / 'output' / 'comparison.html'
    output.parent.mkdir(exist_ok=True)
    template = (HERE / 'viewer.html').read_text(encoding='utf-8')
    payload = json.dumps(compare(args.current), allow_nan=False)
    output.write_text(template.replace('/*DATA*/', payload), encoding='utf-8')
    print(output)
    if not args.no_browser:
        webbrowser.open(output.as_uri())
