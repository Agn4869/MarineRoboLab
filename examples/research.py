"""Guidance and residual identification studies, with optional static site export."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from sea_trials import setup
from marinerobolab.tasks.asv.path_following.course import DT, RPM, STEPS, MODEL, Course, MiniASVCommand
from marinerobolab.tasks.asv.path_following.methods import RatePID, Rudder

ROOT = Path(__file__).resolve().parents[1]


def guidance():
    sys.path.insert(0, str(ROOT/'viewer'))
    from compare import demo, simulate
    bends = demo.default_waypoints()
    straight = [bends[0], demo.Waypoint(0., 235., 1., 5.)]
    records = []
    for speed in (.2, .4, .6):
        for route, path in [('straight', straight), ('turns', bends)]:
            for law in ('los', 'alos'):
                result = simulate(path, law, speed)
                if not result['finished']:
                    raise RuntimeError('Incomplete route')
                err = result['cross_track_error_m']
                time = result['time_s']
                switches = time[np.flatnonzero(np.diff(result['segment_index']))+1]
                mask = np.zeros(len(time), dtype=bool)
                for start in switches:
                    mask |= (time >= start) & (time < start+10)
                records.append(dict(speed=speed, route=route, law=law,
                                    rms=float(np.sqrt(np.mean(err**2))),
                                    time_share=float(mask.mean()),
                                    error_share=float(np.sum(err[mask]**2)/np.sum(err**2))))
    return records


def trajectory(drag, height, seed):
    settings = setup(.18, height, drag)
    plant = Course(seed, model=settings['plant_model'], sea=settings['sea'])
    feedback = plant.reset()
    pid = Rudder(RatePID())
    pid.reset(feedback)
    states, commands = [plant.velocity.copy()], []
    for _ in range(STEPS):
        command = pid.update(feedback, DT)
        commands.append(MiniASVCommand(command, RPM))
        feedback = plant.step(command)
        states.append(plant.velocity.copy())
    return np.array(states), commands


def identify():
    # Fit only the coefficient on r*|r|. Never pass the true plant to the predictor.
    states, commands = trajectory(1.25, .35, 7)
    predicted = [MODEL.acceleration(x, u)[2] for x, u in zip(states, commands)]
    residual = np.diff(states[:, 2])/DT - predicted
    r = states[:-1, 2]
    feature = r * abs(r)
    correction = float(np.linalg.lstsq(feature[:, None], residual, rcond=None)[0][0])
    results = []
    for drag, height in [(1.25, .35), (1.25, .7), (.75, .35)]:
        errors = []
        for seed in (42, 43, 44):
            states, commands = trajectory(drag, height, seed)
            rms = []
            for coefficient in [0., correction]:
                differences = []
                for start in range(0, STEPS, 10):
                    x = states[start].copy()
                    for command in commands[start:start+10]:
                        dx = MODEL.acceleration(x, command)
                        dx[2] += coefficient*x[2]*abs(x[2])
                        x += DT*dx
                    differences.append(x[2]-states[start+10, 2])
                rms.append(float(np.sqrt(np.mean(np.square(differences)))))
            errors.append(rms)
        results.append(dict(drag=drag, height=height, errors=errors))
    return dict(correction=correction, tests=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--publish-data', action='store_true',
                        help='Combine with runs/sea/trials.json in the local site directory')
    args = parser.parse_args()
    data = dict(guidance=guidance(), prediction=identify())
    output = ROOT/'runs/sea'
    output.mkdir(parents=True, exist_ok=True)
    (output/'studies.json').write_text(json.dumps(data, indent=2, allow_nan=False))
    print(output/'studies.json')
    if args.publish_data:
        data.update(json.loads((output/'trials.json').read_text()))
        if any([m['method'] for m in case['results']] != ['PID', 'ADRC', 'PID + PPO']
               for case in data['cases']):
            parser.error('Run python examples/sea_trials.py --learn first')
        (ROOT/'site/studies.js').write_text(
            'const studies = '+json.dumps(data, allow_nan=False, separators=(',', ':'))+';\n')
