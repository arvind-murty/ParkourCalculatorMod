import argparse
import json
from pathlib import Path
import tempfile
import unittest

ROW = dict(mode='Z', cmp='LE', rhs=15.6374, t1=56, name='avoidance:b7 Z-')
CORNER = dict(mode='X', cmp='GE', rhs=1.3001, t1=57, name='avoidance:b7 Z-')


def event(kind, **fields):
    return dict(event='debug', kind=kind, frame=4, node='08b6ad18aa', candidate='1ec77040bb', solve='node', **fields)


def hit_solve():
    """A 10-tick program (run 3, a 5-tick jump onto b6, run 2) clipping b7 Z- in tick 7, with the corner rows it
    inherited: Z slack at state 7 is 15.6374 - 15.3 and X is 1.3001 at state 8."""
    positions = [[1.3, 14. + .2 * s] for s in range(11)]
    positions[7][1], positions[8][0] = 15.3, 1.3001
    return event('solve', branch='4f53cda1cc', rows=[], inherited=[ROW | dict(t1=7), CORNER | dict(t1=8)],
                 status='feasible', termination='search_exhausted', outcome='hit', repeat=False,
                 hit=dict(begin=3, face='b7 Z-', tick=7, position=[1.293026, 3.296736, 15.6375]),
                 sceneCheck=dict(feasible=False, face='b7 Z-', tick=7, axis=2, position=[1.293026, 3.296736, 15.6375]),
                 ticks=10, jumps=[3], grounded=[0, 1, 2, 8, 9], contacts=[[8, 'b6', 1, -1], [6, 'b7 under', 1, 1]],
                 objective=19.5, positions=positions, y=[2.5 + .1 * s for s in range(11)])


class DebugReaderTests(unittest.TestCase):
    def test_inputs_are_runs_and_jumps_onto_their_landing_faces(self):
        from tools.profiling.debug import inputs_text
        self.assertEqual(inputs_text(hit_solve()), '10 ticks: run 3, jump 5 onto B6, run 2')

    def test_a_hit_solve_shows_its_clip_row_slack_and_states_around_the_hit(self):
        from tools.profiling.debug import text
        lines = text(hit_solve()).splitlines()
        self.assertEqual(lines[0], 'solve  frame 4  node 08b6ad18  candidate 1ec77040')
        self.assertIn('  inherited avoidance rows: B7 Z-: Z ≤ 15.6374 at t7; X ≥ 1.3001 at t8', lines)
        self.assertIn('  scene check: B7 Z- in tick 7 phase Z at (1.293026, 3.296736, 15.637500)', lines)
        self.assertIn('  row slack: B7 Z-: Z ≤ 15.6374 at t7: 0.337400; B7 Z-: X ≥ 1.3001 at t8: 0.000000', lines)
        states = [line.split()[0] for line in lines[lines.index('  state         x          z          y') + 1:]]
        self.assertEqual(states, [str(s) for s in range(3, 11)])
        self.assertEqual(len(text(hit_solve(), (7, 8)).splitlines()), lines.index('  state         x          z          y') + 3)

    def test_filters_keep_events_naming_the_face_or_tick(self):
        from tools.profiling.debug import load, matches
        option = event('option', faces=['b2 X+'], rows=[dict(mode='X', cmp='GE', rhs=1.3001, t1=20, name='avoidance:b2 X+')],
                       fate='offered')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'records.jsonl'
            path.write_text('\n'.join(json.dumps(e) for e in (dict(event='header'), hit_solve(), option)) + '\n')
            events = load(path)
        self.assertEqual([e['kind'] for e in events], ['solve', 'option'])

        def kept(**given):
            args = argparse.Namespace(frame=None, node=None, candidate=None, kind=None, face=None, tick=None)
            return [e['kind'] for e in events if matches(e, argparse.Namespace(**(vars(args) | given)))]
        self.assertEqual(kept(face='b7 Z-'), ['solve'])
        self.assertEqual(kept(tick=20), ['option'])
        self.assertEqual(kept(node='08b6', kind=['option']), ['option'])
        self.assertEqual(kept(frame=5), [])

    def test_every_kind_reads(self):
        from tools.profiling.debug import text
        hit_point = dict(hitPoint='4f53cda1cc', origin='', hit=hit_solve()['hit'], rank=[10, -19.5])
        events = [
            event('climb', family='22e53b66aa', source=None, forward=False, best=[56], visit=[[57]], done=False,
                  members=[dict(switches=[56], status='settled', objective=19.5, slack=[0]),
                           dict(switches=[57], status='held', objective=None, slack=[])],
                  skipped=[dict(switch=0, reason='slack')]),
            event('reopen', family='22e53b66aa', hitPoint='4f53cda1cc', switches=[56], switch=0, added=[[CORNER]],
                  reserves=[dict(switches=[55], rank=[10, -19.4], competes=True, path=False, tight=True),
                            dict(switches=[54], rank=[10, -19.3], competes=True, path=True, tight=False)],
                  opened=[[54]]),
            event('walk', order=[dict(branch='93aaadf4dd', rows=[ROW], objective=19.5, alarmed=True,
                                      confirmed=None)], examined=1, stop='end', incumbent=None),
            event('decision', top=[dict(rank=[10, -19.4])], candidates=[hit_point], dropped=[],
                  next='4f53cda1cc'),
            event('encounter', faces=['b7 Z-'], hitTick=56, hitPosition=[0.48, 3.52, 15.6375], stretch=[49, 61],
                  window=[49, 66], start=56, forward=False, run=[169, 176],
                  stayBackStop=dict(phase=176, reason='past'),
                  options=[dict(kind='corner', direction=1, ordinal=0, tick=56, start=True, cost=1.67,
                                rows=[ROW, CORNER]),
                           dict(kind='corner', direction=0, ordinal=1, tick=56, start=True, cost=2.,
                                rows=[ROW, CORNER])],
                  cornersRuledOut=[dict(tick=55, direction=-1, ordinal=0, rows=[ROW | dict(t1=55)])]),
            event('encounter', faces=['b7 Z-'], hitTick=57, hitPosition=[1.29, 3.3, 15.6375], stretch=[49, 61],
                  window=[49, 66], start=57, forward=False, rehit=dict(onto='b7 X+', held=57),
                  options=[dict(kind='extend', start=True, cost=0.0,
                                rows=[CORNER | dict(t1=58)])]),
            event('encounter', faces=['b6+b7 X+'], hitTick=69, hitPosition=[1.3, 1.42, 17.6], stretch=[69, 81],
                  window=[69, 80], start=69, forward=False, turnedOnto=dict(corner='b7 Z-', held=69), options=[]),
        ]
        climb, reopen, walk, decision, encounter, rehit, turned = (text(e).splitlines() for e in events)
        self.assertIn('  family 22e53b66 from the root generator', climb)
        self.assertIn('  no back step on switch 0 (slack)', climb)
        self.assertIn('  asked by B7 Z-: X ≥ 1.3001 at t57', reopen)
        self.assertTrue(any(line.startswith('  switches [55]: ') and line.endswith(', no path past the hit') for line in reopen))
        self.assertTrue(any(line.startswith('  switches [54]: ') and line.endswith(', loose past the hit') for line in reopen))
        self.assertIn('  opens [[54]]', reopen)
        self.assertIn('  examined 1, stopped: end, incumbent -', walk)
        self.assertIn('  expands 4f53cda1', decision)
        self.assertIn('  stay back run: tick 56 phase X to tick 58 phase Z', encounter)
        self.assertIn('  stay back not built: past at tick 58 phase Z', encounter)
        self.assertIn('  1. corner past the + end at t56 (start), cost 1.670000: B7 Z-: Z ≤ 15.6374 at t56; '
                      'X ≥ 1.3001 at t57', encounter)
        self.assertTrue(any(line.startswith('  2. corner through gap 1 at t56') for line in encounter))
        self.assertTrue(any(line.startswith('  ruled out by reachability: corner past the - end at t55:')
                            for line in encounter))
        self.assertIn('  re-hit: extends the corner onto B7 X+ held through state 57', rehit)
        self.assertIn('  1. extend (start), cost 0.000000: B7 Z-: X ≥ 1.3001 at t58', rehit)
        self.assertIn("  holds B6+B7 X+'s side after B7 Z-'s corner, from state 70", turned)


if __name__ == '__main__':
    unittest.main()
