"""python research/learned-search/labels_test.py"""
import importlib.util
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('labels', Path(__file__).with_name('labels.py'))
labels = importlib.util.module_from_spec(spec)
spec.loader.exec_module(labels)


def node(parent, depth):
    return {'parent': parent, 'depth': depth, 'status': 'feasible', 'program': {}}


def record(key, parent, depth, arrival, status='feasible'):
    return {'id': key, 'status': status, 'arrival': arrival, 'value': 1.0, 'ticks': arrival, 'node': key + '-node',
            'parent': parent, 'program': {'decisionDepth': depth}}


def run():
    # Frame 0: a -> b -> c, a -> d. Arrivals r1 (t30, under c), r2 (t25, under d), r3 (unknown, under d).
    # Frame 1 starts from r1: e -> f, arrivals r4 (t60, the route's, under f) and r5 (t70, under
    # u, a decision never solved, so under the frame start).
    # Frame 2 reopens index 1 from r2 and finds nothing. Frame 0 has an infeasible solve under b, a screen under c and
    # an infeasible solve under its start.
    frame0 = {'id': 0, 'index': 0, 'parent': None, 'goal': {}, 'guide': {},
              'nodes': {'a': node(None, 1), 'b': node('a', 2), 'c': node('b', 3), 'd': node('a', 2)},
              'records': [record('r1', 'c', 4, 30), record('r2', 'd', 3, 25), record('r3', 'd', 3, None, 'unknown')],
              'exclusions': [{'node': 'b', 'reason': 'disk_control_relaxation_infeasible'},
                             {'node': 'c', 'reason': 'required_interaction_unreachable'},
                             {'node': None, 'reason': 'disk_control_relaxation_infeasible'}],
              'decisionParents': {}, 'minimumRun': {'b': 'same_face', 'r2-node': 'step'}}
    frame1 = {'id': 1, 'index': 1, 'parent': {'frame': 0, 'candidate': 'r1'}, 'goal': {}, 'guide': {},
              'nodes': {'e': node('r1-node', 5), 'f': node('e', 6)},
              'records': [record('r4', 'f', 7, 60), record('r5', 'u', 6, 70)], 'exclusions': [],
              'decisionParents': {'u': 'r1-node'}, 'minimumRun': {}}
    frame2 = {'id': 2, 'index': 1, 'parent': {'frame': 0, 'candidate': 'r2'}, 'goal': {}, 'guide': {},
              'nodes': {'g': node('r2-node', 4)}, 'records': [], 'exclusions': [],
              'decisionParents': {}, 'minimumRun': {}}
    return {'ticks': 60, 'objective': 1.0, 'frames': [frame0, frame1, frame2]}


def by_id(rows):
    return {row['id']: row for row in rows}


class LabelTest(unittest.TestCase):
    def test_route_and_used_records(self):
        rows = by_id(labels.label_run(run()))
        route = {'a', 'b', 'c', 'r1', 'e', 'f', 'r4'}
        self.assertEqual({key for key, row in rows.items() if row['useful']}, route | {'d', 'r2'})
        self.assertEqual({key for key, row in rows.items() if row['reachesGoal']}, route | {'r5'})
        self.assertEqual({key for key, row in rows.items() if row['onRoute']}, route)

    def test_subtree_counts_and_arrivals(self):
        rows = by_id(labels.label_run(run()))
        self.assertEqual([rows[key]['subtreeSolves'] for key in 'abcd'], [8, 4, 2, 3])
        self.assertEqual(rows['r1']['subtreeSolves'], 1)
        self.assertEqual([rows[key]['subtreeScreened'] for key in 'abcd'], [1, 1, 1, 0])
        self.assertEqual([rows[key]['subtreeArrival'] for key in 'abcd'], [25, 30, 30, 25])
        self.assertIsNone(rows['r3']['subtreeArrival'])
        self.assertEqual((rows['a']['chosenArrival'], rows['e']['chosenArrival']), (30, 60))
        self.assertEqual((rows['b']['minimumRun'], rows['r2']['minimumRun']), ('same_face', 'step'))
        self.assertEqual((rows['r2']['depth'], rows['r2']['kind']), (3, 'arrival'))
        self.assertEqual(rows['r5']['parent'], 'r1-node')
        self.assertEqual({key for key, row in rows.items() if row['chosen']}, {'r1', 'r4'})

    def test_frames_hang_under_their_start(self):
        broken = run()
        broken['frames'][2]['nodes']['g']['parent'] = 'r1-node'
        with self.assertRaises(ValueError):
            labels.label_run(broken)

    def test_route_ties_on_ticks_break_by_objective(self):
        tied = run()
        tied['frames'][1]['records'][1].update(arrival=60, value=0.5)
        rows = by_id(labels.label_run(tied))
        self.assertEqual((rows['r4']['onRoute'], rows['r5']['onRoute']), (True, False))

    def test_equally_good_routes_all_count(self):
        tied = run()
        tied['frames'][2]['records'].append(record('r6', 'g', 5, 60))
        rows = by_id(labels.label_run(tied))
        self.assertEqual({key for key, row in rows.items() if row['onRoute']},
                         {'a', 'b', 'c', 'r1', 'e', 'f', 'r4', 'd', 'r2', 'g', 'r6'})

    def test_route_needs_a_final_arrival(self):
        broken = run()
        broken['ticks'] = 61
        with self.assertRaises(ValueError):
            labels.label_run(broken)


if __name__ == '__main__':
    unittest.main()
