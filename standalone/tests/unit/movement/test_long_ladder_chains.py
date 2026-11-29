from tests.support.paths import AUTONOMY_DATA
import hashlib
import json
import os
import unittest

from parkour_solver.bridge.python_compiler import PythonCompiler
from parkour_solver.validation.scene import check_geometry
from parkour_solver.numerics import prepare, validate


ROOT=AUTONOMY_DATA


@unittest.skipUnless(os.environ.get('PKC_IPOPT_PYTHON'),
                     'Set PKC_IPOPT_PYTHON')
class LongLadderChainTests(unittest.TestCase):
    def test_saved_cold_three_and_prescribed_five_climbs_revalidate_full_scene(self):
        with PythonCompiler() as compiler:
            for name,count,ticks in [('three-climbing-ladders',3,50),('five-climbing-ladders',5,99)]:
                with self.subTest(name=name):
                    e=json.loads((ROOT/'experiments/contact-combinations'/(name+'.json')).read_text())
                    self.assertEqual(hashlib.sha256((ROOT/e['fixture']).read_bytes()).hexdigest(),e['fixtureSha256'])
                    p=prepare(e['problem'])
                    c=validate(p,e['candidate']['yaw'])
                    self.assertTrue(c['feasible'])
                    self.assertEqual(c['positions'],e['candidate']['positions'])
                    self.assertEqual(c['velocity'],e['candidate']['velocity'])
                    self.assertEqual(c['y'],e['candidate']['y'])
                    self.assertEqual(e['plan']['ticks'],ticks)
                    self.assertEqual(len(e['route']['ladderEvents']),count)
                    self.assertTrue(all(sum(v['schedule']['hit'])>=2 for v in e['route']['ladderEvents']))
                    self.assertFalse(any(c['onGround'][1:-1]))
                    self.assertEqual(sum(e['plan']['jump']),1)
                    vertical=dict(vertical=p['vertical'],y=c['y'],vy=c['vy'],onGround=c['onGround'])
                    self.assertTrue(check_geometry(e['geometry'],e['plan'],e['candidate'],vertical,compiler,5)['feasible'])

if __name__=='__main__':
    unittest.main()
