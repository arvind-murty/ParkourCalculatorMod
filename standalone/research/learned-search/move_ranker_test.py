"""python research/learned-search/move_ranker_test.py"""
import importlib.util
import math
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('move_ranker', Path(__file__).with_name('move_ranker.py'))
move_ranker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(move_ranker)


def move(name, kind, ticks, onto, progress, screen=None, offered=True, entries=()):
    return {'move': name, 'screen': screen, 'offered': offered,
            'facts': {'kind': kind, 'ticks': ticks, 'jumps': kind != 'run', 'onto': onto, 'progress': progress,
                      'offset': 0.0, 'entries': list(entries)}}


def state():
    # 0 impossible, 1 a 12-tick jump onto b2 (taken toward a useful arrival), 2 a 14-tick jump onto b2,
    # 3 a run tick, 4 a jump the search never offered, 5 taken toward an arrival that was not useful.
    return {'frame': 1, 'tick': 10, 'facts': {'ticks': 10, 'groundTicks': 3, 'airTicks': 12, 'depth': None, 'gap': 5.0,
                                              'solved': {'status': 'feasible', 'speed': 0.2, 'speedAlong': 0.1}},
            'taken': [{'move': 1, 'records': ['good']}, {'move': 5, 'records': ['bad']}],
            'moves': [move('jump 9t onto b9', 'jump', 9, 'b9', 9.0, screen='required_interaction_unreachable'),
                      move('jump 12t onto b2', 'jump', 12, 'b2', 4.0),
                      move('jump 14t onto b2', 'jump', 14, 'b2', 4.0),
                      move('run 1t onto b1', 'run', 1, 'b1', 0.0),
                      move('jump 12t onto b0', 'jump', 12, 'b0', -3.0, offered=False),
                      move('slab_boost x- 1t onto air', 'slab_boost', 1, None, 1.0,
                           entries=[{'heading': 'forward', 'beyond': True}])]}


USEFUL = {('ip', 'seed1', 'good'): True, ('ip', 'seed1', 'bad'): False}


class MoveRankerTest(unittest.TestCase):
    def test_candidates_are_the_allowed_moves_labelled_by_the_arrivals_and_the_search_offer(self):
        [group] = move_ranker.state_groups([('ip', 'seed1', state())], USEFUL)
        self.assertEqual([1, 2, 3, 4, 5], [c['index'] for c in group['candidates']])
        self.assertEqual([1, 0, 0, None, None], [c['label'] for c in group['candidates']])
        self.assertEqual([1, 0, 0, 0, None], [c['labelAll'] for c in group['candidates']])
        self.assertEqual('ip', group['family'])

    def test_with_records_the_recorded_moves_are_the_generated_ones_and_solved_ones_exact_negatives(self):
        s = state()
        classes = [None, None, 'solved_infeasible', None, 'solved_feasible', None]
        for m, c in zip(s['moves'], classes):
            m['record'] = {'class': c} if c else None
        [group] = move_ranker.state_groups([('ip', 'seed1', s)], USEFUL)
        self.assertEqual([1, 0, None, 0, None], [c['label'] for c in group['candidates']])
        self.assertEqual([1, 0, None, 0, None], [c['exact'] for c in group['candidates']])
        # The run tick the search never generated ranks first among every allowed move, not among the generated.
        scores = [[3.0, 2.0, 5.0, 1.0, 0.0]]
        result = move_ranker.report([group], {'s': scores})
        self.assertEqual(0.5, result['all']['s']['mrr'])
        self.assertEqual(1.0, result['generated moves']['s']['mrr'])
        self.assertEqual(1.0, result['exact negatives']['s']['mrr'])
        self.assertEqual(1, result['exact negatives']['s']['states'])

    def test_a_state_without_a_useful_taken_move_is_left_out(self):
        s = state()
        s['taken'] = [{'move': 5, 'records': ['bad']}]
        self.assertEqual([], move_ranker.state_groups([('ip', 'seed1', s)], USEFUL))

    def test_features_compare_a_move_with_the_other_candidates_of_its_state(self):
        [group] = move_ranker.state_groups([('ip', 'seed1', state())], USEFUL)
        rows = move_ranker.features(group)
        self.assertEqual([0.0, 0.0, 4.0, 7.0, 3.0], [r['progressGap'] for r in rows])
        self.assertEqual(0, rows[0]['extraTicks'])
        self.assertEqual(2, rows[1]['extraTicks'])
        self.assertTrue(math.isnan(rows[4]['extraTicks']))
        self.assertEqual((1, 1), (rows[4]['forward'], rows[4]['airborne']))
        self.assertEqual([3, 3, 3, 3, 3], [r['groundTicks'] for r in rows])
        self.assertTrue(math.isnan(rows[0]['depth']))
        self.assertEqual(0.2, rows[0]['speed'])
        s = state()
        s['facts']['solved'] = {'status': 'untested', 'speed': 0.2, 'speedAlong': 0.1}
        [group] = move_ranker.state_groups([('ip', 'seed1', s)], USEFUL)
        self.assertTrue(math.isnan(move_ranker.features(group)[0]['speed']))

    def test_baselines_and_metrics_rank_the_positive(self):
        [group] = move_ranker.state_groups([('ip', 'seed1', state())], USEFUL)
        self.assertEqual(1, move_ranker.rank_of_positive(group, move_ranker.generator_scores(group)))
        self.assertEqual(1, move_ranker.rank_of_positive(group, move_ranker.progress_scores(group)))
        worst = [-s for s in move_ranker.progress_scores(group)]
        # Ranked among every allowed move, the unlabelled ones included (the model ranks them all at run time).
        self.assertEqual(5, move_ranker.rank_of_positive(group, worst))
        m = move_ranker.metrics([group, group], [move_ranker.progress_scores(group), worst])
        self.assertEqual((2, 0.5, 0.5, 0.5, 0.6), (m['states'], m['top1'], m['recall2'], m['recall3'], m['mrr']))


if __name__ == '__main__':
    unittest.main()
