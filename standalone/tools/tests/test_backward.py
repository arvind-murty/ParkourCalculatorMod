import json
from pathlib import Path
import tempfile
import unittest


def move(begin, end, name, onto, run=False, visits=(), keeps=None):
    to = dict(face=onto) if keeps is None else dict(face=onto, keepsHeight=keeps)
    return dict(ticks=[begin, end], name=name, run=run, to=to, visits=[dict(tick=t, face=f) for t, f in visits], **{'from': dict(face='b1')})


def report(termination='first_feasible', route=True, open_routes=(), total=6):
    """A saved backward solve: two run ticks and a jump onto b2, past b3's Z- side and a hole in b2's floor."""
    moves = [move(0, 1, 'run', 'b1', True), move(1, 2, 'run', 'b1', True), move(2, 6, 'jump', 'b2', visits=[(6, 'b2')])]
    best = dict(plan=dict(ticks=6), candidate=dict(positions=[[t, -t] for t in range(7)], velocity=[[.3, .4]]*7, yaw=[90.]*6),
                movementProgram=dict(profile=dict(position=[1.]*7, grounded=[True]*3+[False]*3+[True], jump=[False, False, True, False, False, False])),
                route=dict(constraints=[dict(name='avoidance:b3 Z-', t1=t) for t in (3, 4, 4)]+[dict(name='avoidance:b2 floor missing#1', t1=6)]))
    return dict(validation=[dict(passed=True)] if route else [], result=dict(
        termination=termination, elapsedSeconds=2., best=best if route else None, work=dict(solverCalls=9, frameEnds=1),
        task=dict(scene=dict(blocks=[dict(id='b1', solidIndex=0)], collisionScene=dict(solids=[[0, 0, 0, 1, 1, 1]]))),
        backwardSearch=dict(totalTicks=total, anchors=[dict(face='b1', earliestTick=0), dict(face='b2', earliestTick=5)],
                            route=moves if route else None, openRoutes=list(open_routes), moves=12, places=3, movesThatHitAlone=4,
                            lists=dict(tried=7, impossible=2, hits=3, undecided=1),
                            wholeRoutes=dict(work=int(route), open=len(open_routes), impossible=4, hit=2, notAllowed=0), solves=30, sceneChecks=20,
                            byFace=[dict(face='b1', clear=1, impossible=2, hits=0, undecided=1), dict(face='b2', clear=0, impossible=0, hits=3, undecided=0)],
                            undecidedRepairs=[dict(why='out_of_tries', repairs=2, moves='jump>b2', firstTick=None, solves=2000, lists=5, listSolves=6),
                                              dict(why='unplanned_step', repairs=1, moves='run 1, jump>b2', firstTick=1, solves=40, lists=0, listSolves=0)]
                                             +[dict(why='out_of_tries', repairs=2, moves=f'run {n}', firstTick=None, solves=3, lists=1, listSolves=1) for n in range(1, 11)],
                            seconds=dict(setup=.5, repair=1., fullStrength=.25))))


class BackwardReportTests(unittest.TestCase):
    def test_the_page_shows_the_answer_move_by_move(self):
        from tools.profiling.backward import render
        page = render(report())
        self.assertIn('| Best route ticks | 6 |', page)
        self.assertIn('| Search ended | 2.0 s, it found a route that works |', page)
        self.assertIn('| Independent replays | 1/1 passed |', page)
        # Run ticks in a row are one line.
        self.assertIn('| 0–2 | run 2 | B1 | 0.000, 0.000 | 0.500 |  |', page)
        self.assertIn('| 2–6 | jump | B2 | 2.000, -2.000 | 0.500 | B2 at 6, earliest 5 |', page)
        self.assertIn('| B3 Z- | t3-4 |', page)
        self.assertIn('| the missing floor of B2 | t6 |', page)
        self.assertIn('| Whole routes tried | 7: 1 worked, 0 not settled, 4 impossible at full strength, 2 always hit |', page)
        self.assertIn('| B2 | 0 | 0 | 3 | 0 |\n| **All** | 1 | 2 | 3 | 1 |', page)
        self.assertIn('- Undecided: 2 repairs of "jump>b2" ran out of tries (2,000 solves). 5 lists were followed with them (6 solves, 20% of all).\n', page)
        self.assertIn('- Undecided: 1 repair of "run 1, jump>b2" ended without an answer, the game steps up where no step is planned (first on tick 1) '
                      '(40 solves). No list was followed with them.\n', page)
        self.assertIn('- 4 more repairs of 2 other runs of moves (6 solves).\n', page)
        self.assertIn('| B1 | [0, 1] | [0, 1] | [0, 1] |', page)
        self.assertNotIn('not settled\n', page)

    def test_it_says_what_keeps_the_answer_from_being_a_proof(self):
        from tools.profiling.backward import render
        page = render(report(open_routes=[dict(ticks=5, reason='not_proven', moves='run 1, jump>b2')]))
        self.assertIn('It is no proof that none exists: 1 whole route of at most as many ticks is not settled.', page)
        self.assertIn('| 5 | a way past every wall, but no answer at full strength | run 1, jump>b2 |', page)

    def test_a_run_without_a_route_says_how_far_it_got(self):
        from tools.profiling.backward import render
        page = render(report('deadline', route=False, total=41))
        self.assertIn('| Best route ticks | none |', page)
        self.assertIn('2.0 s, out of time', page)
        self.assertIn('Every row of moves that could end in fewer than 41 ticks was tried, and no route worked.', page)
        self.assertIn('| B2 | 5 |', page)
        self.assertNotIn('## The route', page)
        self.assertIn('It stopped in the setup', render(report('cancelled', route=False, total=0)))
        self.assertIn('No route works among the moves', render(report('search_exhausted', route=False)))

    def test_trace_writes_a_backward_solves_files(self):
        from tools.profiling.trace import write
        with tempfile.TemporaryDirectory() as directory:
            stop = write(directory, report(), [])
            self.assertEqual(stop, dict(ending='first_feasible', totalTicks=6, openRoutes=0))
            self.assertEqual({p.name for p in Path(directory).iterdir()}, {'report.md', 'routes.json'})
            answer = json.loads((Path(directory)/'routes.json').read_text())['answer']
            self.assertEqual(len(answer['ticks']), 7)
            self.assertEqual(answer['ticks'][2], dict(tick=2, position=[2, 1., -2], onGround=True, velocity=[.3, .4], yaw=90., jump=True, move=2))
            self.assertEqual(answer['ticks'][6], dict(tick=6, position=[6, 1., -6], onGround=True))


if __name__ == '__main__':
    unittest.main()
