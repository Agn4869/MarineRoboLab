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


def test_handbook_index_and_examples():
    node = shutil.which("node")
    if not node:
        pytest.skip("Node.js needed for handbook calculations")
    script = r"""
    const fs = require('fs');
    const src = ['knowledge','lessons','handbook-data'].map(
        name=>fs.readFileSync('site/'+name+'.js','utf8')).join('\n');
    console.log(require('vm').runInNewContext(src + `
      const ids=new Set(notes.map(n=>n[0]));
      for(const c of chapters){
        if(!lessons.some(l=>l.id===c.lab)||!c.nodes.every(n=>ids.has(n)))throw Error(c.id);
        if(c.units.length!==8)throw Error(c.id);
        for(const u of c.units){
          if(!(u.min<=u.start&&u.start<=u.max&&u.min<u.max))throw Error(u.title);
          for(let k=0;k<=400;k++){
            if(!Number.isFinite(u.calc(u.min+k*(u.max-u.min)/400)))throw Error(u.title);
          }
        }
      }
      const value=(c,j,x)=>chapters[c-1].units[j-1].calc(x);
      JSON.stringify({chapters:chapters.map(c=>[c.id,c.source]),
        checks:[value(6,2,1),value(7,2,8),value(10,6,1),value(12,3,5),
                value(13,4,2),value(14,6,30),value(19,6,-2),value(20,5,25)]})
    `))
    """
    data = json.loads(subprocess.check_output([node, "-e", script], cwd=ROOT))
    expected = [str(n) for n in range(1, 17)] + list("ABCDX")
    assert [c[0] for c in data['chapters']] == expected
    for _, source in data['chapters']:
        path = (ROOT / 'src/marinerobolab/tasks/asv/path_following' / source[5:] if source.startswith('mini:')
                else ROOT / 'src/simulation/simulation' / source)
        assert path.is_file()
    assert data['checks'] == pytest.approx([
        2000 * math.pi / 3, 3 * (1 - math.exp(-1)), 3.3, -15, .5, 4.5, 9, 2])
