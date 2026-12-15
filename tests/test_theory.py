"""Check links and compare the offline teaching widgets with the Python models."""
import json
import math
from pathlib import Path
import shutil
import subprocess

import pytest

from simulation.control.otter_allocation import OtterControlAllocator
from simulation.control.pid import PIDController
from simulation.core.simulator_3dof import pose_derivative_ned
from simulation.dynamics.otter_3dof import Otter3DOF
from simulation.guidance.los import LineOfSightGuidance
from simulation.planning.waypoint_path import PathSegment, Waypoint

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def widgets():
    node = shutil.which("node")
    if not node:
        pytest.skip("Node.js needed for the JS/Python lesson comparisons")
    script = r"""
    const fs=require('fs');
    const load=name=>fs.readFileSync('site/'+name+'.js','utf8');
    const context=require('vm').createContext({});
    const js=['knowledge','lessons','theory-lab'].map(load).join('\n');
    const out=require('vm').runInContext(js + `
    const values = [
      drawings.frames(-30,2,1), drawings.los(8,12), drawings.los(-8,12),
      drawings.thrust(0,10), drawings.feedback(12,3,0),
      drawings.estimate(6,1,4), drawings.turn(6,12)
    ];
    JSON.stringify({lessons,ids:notes.map(n=>n[0]),widgets:Object.keys(drawings),
                    values:values.map(v=>v[2])})`,context);
    console.log(out);
    """
    return json.loads(subprocess.check_output([node, "-e", script], cwd=ROOT))


def test_lesson_links(widgets):
    lessons = widgets['lessons']
    assert len(lessons) == len({l['id'] for l in lessons}) == len(widgets['widgets'])
    for lesson in lessons:
        assert lesson['id'] in widgets['widgets']
        assert lesson['ids'] and set(lesson['ids']) <= set(widgets['ids'])
        path = lesson['file']
        if not path.startswith("examples/"):
            path = 'src/simulation/simulation/' + path
        assert 0 < lesson['line'] <= len((ROOT / path).read_text().splitlines())


def test_teaching_values(widgets):
    heading, east, west, thrust, rudder, depth, rate = widgets['values']
    n, e, _ = pose_derivative_ned([0, 0, -math.pi/6], [2, 0, 0])
    assert heading == f'航迹角 {math.degrees(math.atan2(e+1, n)):.1f}°'
    path = PathSegment(Waypoint(0, 0), Waypoint(100, 0))
    for offset, display in [(8, east), (-8, west)]:
        cmd = LineOfSightGuidance(12).calculate([0, offset], path)
        assert display == f'{math.degrees(cmd.desired_course_rad):.1f}°'
    forces = OtterControlAllocator(Otter3DOF()).allocate_forces(0, 10)
    assert thrust == f'{forces.left_n:.1f} / {forces.right_n:.1f} N'
    command = PIDController(3, output_limits=(-25, 25)).update(12, .1)
    assert rudder == f'{command:.1f}°'
    assert depth == '4.40 m'
    assert rate == f'{.4 * 12 * (1-math.exp(-1)):.2f} °/s'
