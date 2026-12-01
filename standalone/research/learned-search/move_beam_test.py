"""python research/learned-search/move_beam_test.py (the training environment: numpy)"""
import importlib.util
import math
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('move_beam', Path(__file__).with_name('move_beam.py'))
move_beam = importlib.util.module_from_spec(spec)
spec.loader.exec_module(move_beam)


class ByTicks:
    """A stand-in model: fewer ticks score higher."""
    def predict(self, x):
        ticks = move_beam.move_ranker.FEATURES.index('ticks')
        return [-row[ticks] for row in x]


def move(name, ticks, screen=None):
    return {'move': name, 'screen': screen,
            'facts': {'kind': 'jump', 'ticks': ticks, 'jumps': True, 'onto': None, 'progress': 0.0, 'offset': 0.0,
                      'entries': []}}


class MoveBeamTest(unittest.TestCase):
    def test_a_state_s_allowed_moves_form_a_distribution_and_variants_of_one_move_share_their_mass(self):
        line = {'facts': {'groundTicks': 1, 'airTicks': 0, 'depth': 1.0, 'gap': 3.0},
                'moves': [move('jump 2t onto air', 2), move('jump 2t onto air', 2), move('jump 3t onto air', 3),
                          move('jump 1t onto air', 1, screen='required_interaction_unreachable')]}
        dist = move_beam.distribution(ByTicks(), line)
        self.assertEqual({'jump 2t onto air', 'jump 3t onto air'}, set(dist))
        self.assertAlmostEqual(1.0, sum(math.exp(logp) for logp, _, _ in dist.values()))
        self.assertAlmostEqual(2 * math.e ** -2 / (2 * math.e ** -2 + math.e ** -3),
                               math.exp(dist['jump 2t onto air'][0]))
        self.assertEqual((1, 2), (dist['jump 2t onto air'][2], dist['jump 3t onto air'][2]))

    def test_landing_on_a_stage_s_anchor_starts_the_next_stage_in_order(self):
        stages = [('b20', '0,0;1,1'), ('b22', '1,1;2,0')]
        self.assertEqual(1, move_beam.stage_of(stages, [{'onto': 'b19'}, {'onto': None}, {'onto': 'b20'}]))
        self.assertEqual(2, move_beam.stage_of(stages, [{'onto': 'b20'}, {'onto': 'b22'}]))
        self.assertEqual(0, move_beam.stage_of(stages, [{'onto': 'b22'}]))


if __name__ == '__main__':
    unittest.main()
