"""Verify published frames against the same S175 run used by the viewer."""
import json
import math
from pathlib import Path

import numpy as np

from compare import compare


def test_published_frames():
    path = Path(__file__).resolve().parents[1] / 'site' / 'frames.js'
    js = path.read_text(encoding='utf-8').strip()
    data = json.loads(js.removeprefix('const replay = ').removesuffix(';'))
    reference = compare()
    assert data['path'] == reference['path']
    for run in reference['runs']:
        record = data[run['mode'].lower()]
        assert math.isclose(record['rms'], run['rms'])
        frames = record['frames']
        rows = run['rows'][::10]
        if rows[-1] != run['rows'][-1]:
            rows.append(run['rows'][-1])
        np.testing.assert_allclose(
            [[f['t'], f['east'], f['north']] for f in frames],
            np.array(rows)[:, :3], atol=5.1e-6)
        for seq, frame in enumerate(frames, 1):
            packet = frame['packet']
            assert packet['head']['packageSeq'] == seq
            c = packet['content']
            assert math.isclose(c['speed'], math.hypot(c['northSpeed'], c['eastSpeed']))
            assert 0 <= c['heading'] < 360 and 0 <= c['course'] < 360
            assert abs((c['latitude'] - 30) * 110852 - frame['north']) < .001
            assert abs((c['longitude'] - 120) * 96486 - frame['east']) < .001
