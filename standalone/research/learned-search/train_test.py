# Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
"""python research/learned-search/train_test.py (in the training environment, with LightGBM)"""
import importlib.util
import unittest
from pathlib import Path

import numpy as np

spec = importlib.util.spec_from_file_location('train', Path(__file__).with_name('train.py'))
train = importlib.util.module_from_spec(spec)
spec.loader.exec_module(train)


def row(key, parent, kind, solves, arrival=None, chosen=False, turnaround=False):
    return {'set': 'ip', 'run': 'seed1', 'frame': 0, 'id': key, 'parent': parent, 'kind': kind,
            'status': 'feasible', 'subtreeSolves': solves, 'subtreeArrival': arrival, 'chosenArrival': 30,
            'chosen': chosen, 'onRoute': chosen, 'features': {'turnaround': turnaround}}


def frame():
    # a -> b; r1 (t30, chosen) under b, r2 (t34) under a, r3 (t40) under the frame start.
    return [row('a', None, 'node', 5, 30), row('b', 'a', 'node', 2, 30), row('r1', 'b', 'arrival', 1, 30, True),
            row('r2', 'a', 'arrival', 1, 34), row('r3', None, 'arrival', 1, 40)]


class ReplayTest(unittest.TestCase):
    def replay(self, rows, scores, threshold=0.5):
        return train.replay(rows, train.frames_of(rows), np.array(scores, dtype=float), threshold)

    def test_holding_a_dead_branch_saves_without_loss(self):
        self.assertEqual(self.replay(frame(), [1, 1, 1, 0, 1]),
                         {'saved': 1, 'failed': 0, 'changed': 0, 'routeHit': 0, 'ticksLost': 0})

    def test_holding_the_chosen_arrival_changes_the_frame(self):
        self.assertEqual(self.replay(frame(), [1, 0, 1, 1, 1]),
                         {'saved': 2, 'failed': 0, 'changed': 1, 'routeHit': 1, 'ticksLost': 4})

    def test_holding_a_subtree_saves_it_once(self):
        self.assertEqual(self.replay(frame(), [0, 0, 0, 0, 1])['saved'], 5)

    def test_holding_every_arrival_fails_the_frame_and_saves_nothing(self):
        self.assertEqual(self.replay(frame(), [0, 1, 1, 1, 0]),
                         {'saved': 0, 'failed': 1, 'changed': 0, 'routeHit': 0, 'ticksLost': 0})

    def test_turnaround_rows_are_never_held(self):
        rows = frame()
        rows[3]['features']['turnaround'] = True
        self.assertEqual(self.replay(rows, [1, 1, 1, 0, 1])['saved'], 0)


if __name__ == '__main__':
    unittest.main()
