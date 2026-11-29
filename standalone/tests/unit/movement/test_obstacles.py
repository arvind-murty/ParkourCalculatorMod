from tests.support.paths import AUTONOMY_DATA
import copy
import json
from pathlib import Path
import unittest

from parkour_solver.scene.normalize import prepare_scene
from parkour_solver.constraints.avoidance import blockage_counts, blockage_usage, gate_timeline
from parkour_solver.scene.geometry import BODY_HEIGHT, expanded_box
from parkour_solver.scene.route import HALF_WIDTH, prepare_route, schedule
from tests.support.block_coefficients import Coefficients
from parkour_solver.numerics import prepare


FIXTURES = AUTONOMY_DATA / 'fixtures'


def scene():
    return json.loads((FIXTURES / 'obstacle-wide-neo.json').read_text())


class ObstacleGeometryTests(unittest.TestCase):
    def test_collision_boxes_derive_supports_and_survive_normalization_without_mutation(self):
        request = scene()
        original = copy.deepcopy(request)
        result = prepare_scene(request)
        self.assertEqual(request, original)
        self.assertEqual(result, prepare_scene(result))
        self.assertEqual(result['collisionScene']['solids'][1], request['blocks'][1]['boxes'][0])
        self.assertEqual(result['blocks'][1]['top'], 4)
        self.assertEqual(result['blocks'][1]['solidIndex'], 1)

    def test_multipart_supports_remain_separate_with_their_actual_gap(self):
        request = scene()
        request['blocks'][1]['boxes'].append([5, 0, .25, 6, 4, .75])
        result = prepare_scene(request)
        parts = [b for b in result['blocks'] if b['sourceBlock'] == 'wall']
        self.assertEqual([b['id'] for b in parts], ['wall#0', 'wall#1'])
        self.assertLess(parts[0]['bounds'][1], parts[1]['bounds'][0])
        self.assertEqual(len(result['collisionScene']['solids']), 4)

    def test_geometry_requires_vertical_bounds_coverage_and_consistent_supports(self):
        for change in ('missing_bottom', 'outside', 'bad_support', 'unsupported_medium', 'incoming_hit'):
            with self.subTest(change=change):
                request = scene()
                if change == 'missing_bottom':
                    request['blocks'][1]['boxes'] = [[1, 2, 3, 4]]
                elif change == 'outside':
                    request['geometryBounds'][3] = 1
                elif change == 'incoming_hit':
                    request['initial']['previousHorizontalCollision'] = True
                else:
                    request = prepare_scene(request)
                    if change == 'bad_support':
                        request['blocks'][1]['top'] = 1
                    else:
                        request['collisionScene']['fluids'] = [[0, 0, 0]]
                with self.assertRaises(ValueError):
                    prepare_scene(request)

    def test_body_clearance_uses_the_head_and_the_actual_bottom(self):
        box = expanded_box([1, 0, 1, 2, 4, 2])
        self.assertEqual(box, [1 - HALF_WIDTH, -BODY_HEIGHT, 1 - HALF_WIDTH,
                               2 + HALF_WIDTH, 4, 2 + HALF_WIDTH])


if __name__ == '__main__':
    unittest.main()
