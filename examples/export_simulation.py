"""Convert the S175 replay into offline MQTT teaching frames, without a broker."""
import argparse
from datetime import datetime, timedelta
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'viewer'))
import compare  # noqa: E402


def export(simulator):
    sys.path.insert(0, str(simulator / 'python'))
    from usv_simulator.models import ControlCommand, VesselState
    from usv_simulator.mqtt_bridge import MqttBridge

    origin = dict(origin_latitude=30., origin_longitude=120.)
    path = compare.demo.default_waypoints()
    data = dict(origin=origin, path=[[p.east_m, p.north_m] for p in path])
    for mode in ('los', 'alos'):
        trace = compare.simulate(path, mode, .2)
        bridge = MqttBridge({}, origin, ControlCommand(), simulator)
        rows = []
        # Intercept the public encoder before any network I/O. Use a fixed
        # synthetic wall clock so identical inputs give identical recordings.
        with patch.object(bridge.client, 'publish') as publish, \
                patch('usv_simulator.mqtt_bridge.datetime') as clock:
            bridge._connected.set()
            publish.return_value.rc = 0
            last = len(trace['time_s']) - 1
            for i in sorted(set(range(0, last, 10)) | {last}):
                t = float(trace['time_s'][i])
                n, e, yaw = trace['pose_ned'][i]
                vn, ve = trace['ground_velocity_ned'][i][:2]
                u, v, r = trace['velocity_frd'][i]
                state = VesselState(
                    u_r=u, v_r=v, r=r, x=n, y=e, north_speed=vn, east_speed=ve,
                    heading_acc=0., true_course_deg=math.degrees(trace['course_rad'][i]) % 360,
                    yaw_deg=math.degrees(yaw) % 360, beta_deg=math.degrees(trace['sideslip_rad'][i]))
                clock.now.return_value = datetime(2026, 1, 1) + timedelta(seconds=t)
                bridge.publish_state(t, state)
                topic, payload = publish.call_args.args
                if topic != '4321' or publish.call_count != len(rows) + 1:
                    raise ValueError('Unexpected MQTT encoder behavior')
                rows.append(dict(t=round(t, 3), east=e, north=n, packet=json.loads(payload)))
        errors = trace['cross_track_error_m']
        data[mode] = dict(frames=rows, rms=math.sqrt(float((errors**2).mean())))
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('simulator', type=Path, help='local usv-fmu-simulator checkout')
    args = parser.parse_args()
    js = json.dumps(export(args.simulator.resolve()), allow_nan=False, separators=(',', ':'))
    (ROOT / 'site/frames.js').write_text('const replay = ' + js + ';\n', encoding='utf-8')
