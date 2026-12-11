import unittest


class TraceTests(unittest.TestCase):
    def test_stop_report_links_unknown_requests_to_live_routes(self):
        from tools.profiling.trace import counted_as, request_owners, stop_report
        def record(name, status, node, attempts, unresolved=()):
            return dict(id=name, status=status, nodeFeasibility=dict(status=node),
                        program=dict(repairState=dict(attemptLog=[dict(problemHash=h) for h in attempts],
                                                      unresolved=list(unresolved), pending=[])))
        rejected = dict(id=1, goal=dict(kind='landing', face='b3'), generation={},
                        records=[record('a','unknown','oracle_rejected',['h1'])])
        finish = dict(id=4, goal=dict(kind='landing', face='b7'), generation=dict(continuation=dict()),
                      records=[record('b','feasible','feasible',['h2','h3'],[dict(score=-1.)])])
        stale = dict(finish, records=[record('b','feasible','feasible',['h2'])])
        state = dict(dfs=dict(frames=[rejected, stale], stack=[], suspended=[finish]))
        owners = request_owners(state)
        requests = [dict(index=1, fingerprint='h1', status='unknown', workerStatus='Infeasible_Problem_Detected'),
                    dict(index=2, fingerprint='h3', status='unknown', workerStatus='Infeasible_Problem_Detected'),
                    dict(index=3, fingerprint='h4', status='feasible'),
                    dict(index=4, fingerprint='h5', status='unknown', backend='clarabel', workerStatus='NumericalError')]
        for request in requests:
            request['owners'] = owners.get(request['fingerprint'], [])
        report = stop_report(state, requests)
        self.assertEqual(report['suspendedFrames'], [dict(frame=4, goal='b7', records=1, unresolvedBranches=1,
                                                          pendingBranches=0)])
        self.assertEqual([r['record'] for r in report['oracleRejectedRoutes']], ['a'])
        self.assertEqual([(r['index'], [o['record'] for o in r['owners']]) for r in report['unknownRequests']],
                         [(1, ['a']), (2, ['b']), (4, [])])
        self.assertEqual(requests[2]['owners'], [])
        # Every unsolved Clarabel request is an infeasible verdict, whatever its status.
        self.assertEqual(counted_as(report['unknownRequests'][2]), 'infeasible (disk relaxation)')

    def test_alternatives_without_a_solution_name_the_check_that_proved_them_infeasible(self):
        from tools.profiling.trace import alternative_outcome, branch_key, repair_trace, solve_text
        certificate = dict(reason='disk_control_relaxation_infeasible')
        none = branch_key([])
        repair = dict(attemptLog=[dict(problemHash='p', status='blocked', certificate=certificate),
                                  dict(problemHash='i', status='unknown'), dict(problemHash='r', status='unknown')],
                      completed=[dict(branch=none, rows=[], status='unknown', proven=True, certificates=[certificate],
                                      problemHashes=['p']),
                                 dict(branch=none, rows=[], status='unknown', oracleRejected=True, problemHashes=['i']),
                                 dict(branch=none, rows=[], status='unknown', problemHashes=['r'])])
        requests = dict(i=dict(index=8, workerStatus='Infeasible_Problem_Detected', seconds=.37),
                        r=dict(index=9, workerStatus='Maximum_CpuTime_Exceeded'))
        proven, local, kept = repair_trace(repair)['alternatives']
        self.assertEqual([alternative_outcome(a, requests) for a in (proven, local, kept)],
                         ['infeasible (disk control relaxation)', 'infeasible (IPOPT local)', 'unknown'])
        self.assertEqual(solve_text(proven['solves'][0], requests), 'infeasible (disk control relaxation)')
        self.assertEqual(solve_text(local['solves'][0], requests),
                         'request 8 infeasible (IPOPT local), IPOPT Infeasible_Problem_Detected, 0.37 s')

    def test_generator_rejections_are_grouped_per_frame_with_their_innermost_proof(self):
        from tools.profiling.trace import exclusion_lines, generator_exclusions
        far = dict(ruledOut=True, reason='all_interaction_alternatives_excluded', alternatives=[dict(
            ruledOut=True, reason='interaction_distance_unreachable', tick=t, phase='Y', gap=4.2, travelUpperBound=2.5)
            for t in (3,)])
        result = dict(interactionGate=dict(exclusions=[
            dict(owner='b1', role='landing', frame=0, horizontal=[1., 2., 3., 4.], input=t, proof=far) for t in (3, 4, 6)]))
        frames = generator_exclusions(result)
        landing, = frames[0]
        self.assertEqual((landing['count'], landing['ticks'], landing['area']),
                         (3, [3, 4, 6], 'X [1.000, 3.000] × Z [2.000, 4.000]'))
        self.assertIn('| B1 landing | X [1.000, 3.000] × Z [2.000, 4.000] | t3-4, t6 | distance reachability | 3 | '
                      'at tick 3 the nearest point is 4.200 blocks away, travel at most 2.500 |', exclusion_lines(frames[0]))

    def test_route_trace_links_alternatives_solves_and_inherited_rows(self):
        from tools.profiling.trace import branch_key, route_trace, side as label
        def side(axis, direction, plane):
            bound = dict(axis=axis, direction=direction, plane=plane)
            return dict(key=[[axis, direction, plane]], bounds=[bound], region=[None]*4,
                        axis=axis, direction=direction, plane=plane)
        corner = dict(side('X', 1, 1.), axis='XZ', bounds=[side('X', 1, 1.)['bounds'][0], side('Z', 1, 2.)['bounds'][0]])
        self.assertEqual(label(corner), 'X+Z+')
        landing = dict(mode='X', t1=3, cmp='GE', rhs=1., name='normal:landing')
        avoid = dict(mode='Z', t1=2, cmp='LE', rhs=-2., name='avoidance')
        def record(name, key, rows, repair=None, witness=None):
            return dict(id=name, candidateKey=key, status='feasible', ticks=4, nodeFeasibility=dict(status='feasible'),
                        witness=witness, program=dict(profile=dict(positionConstraints=rows, jump=[True, False, False, False],
                            contactEvents=[dict(offset=3, axis='Y', direction=-1, face='b2', role='landing')]),
                            guideSeedYaw=[1.],
                                                      repairState=repair or {}))
        branch_rows, later_rows = [dict(t1=2, mode='Z', cmp='LE', rhs=-2.)], [dict(t1=3, mode='Z', cmp='LE', rhs=-2.)]
        branch, later = branch_key(branch_rows), branch_key(later_rows)
        point = dict(status='settled', held=[], pending=0)
        repair = dict(completed=[dict(branch=branch, rows=branch_rows, status='feasible', validationStatus='passed',
                                      problemHashes=['h1']),
                                 dict(branch=later, rows=later_rows, status='feasible', validationStatus='accepted',
                                      problemHashes=[])],
                      families=dict(f=dict(source=None, done=True, forward=False, points=[
                          dict(point, switches=[2], rank=[4, 2.], objective=-2., keys=[branch]),
                          dict(point, switches=[3], rank=[4, 2.1], objective=-2.1, keys=[later]),
                          dict(point, switches=[4], status='held', rank=None, objective=None, held=[{}], keys=['k4'])])),
                      interactionChoices={branch: [dict(owner='b6', faces=[side('Z', -1, -2.), side('X', -1, 0.)])]},
                      incumbent=dict(rows=branch_rows),
                      attemptLog=[dict(status='feasible', problemHash='h1')],
                      constraintGeneration=dict(items=[dict(owner='b6', faces=['b6'], begin=0, end=2),
                                                       dict(contactCheck={})],
                          metrics=dict(excludedFaces=2), encounterLog=[dict(faces=['b6'], owner='b6',
                              segment=[0, 2], possiblePhases=[[1, 'X']], sides=[side('X', -1, 0.), side('X', 1, 1.)],
                              coveredPhases=[[3, [0]]], excludedFaces=[[4, 1]], verticalClear=[], uncertain=[])],
                          droppedOptions=[dict(faces=['b6'], segment=[0, 2], reason='duplicate', rows=[avoid])],
                          screenExclusions=[dict(rowsHash='r', proof=dict(ruledOut=True, state=2, axis=1,
                              reason='interval_reach_contradiction'), item=0, optionRows=[avoid])]))
        parent = record('p', 'k0', [landing], repair, dict(problemHash='h1', candidate=dict(objective=-2.), plan=dict(ticks=4, walls=[
            dict(avoid, t2=2), dict(mode='F', t1=0, cmp='GE', rhs=0.), dict(landing, name='checkpoint_probe:x')])))
        sibling = record('s', 'k0', [landing], witness=dict(problemHash='h1', candidate=dict(objective=-2.), plan=dict(ticks=4),
            geometryCheck=dict(feasible=True, face='b3 Z-', tick=3, axis=2, deferred='b2')))
        child = record('c', 'k1', [landing, dict(avoid, t2=2)])
        state = dict(dfs=dict(frames=[dict(id=0, goal=dict(kind='landing', face='b2'), parent=None, records=[parent, sibling]),
                                      dict(id=1, goal=dict(kind='landing', face='b3'), parent=dict(frame=0, candidate='p'),
                                           records=[child])]))
        routes = {r['record']: r for r in route_trace(state)}
        trace = routes['p']['repair']
        self.assertEqual([e['owner'] for e in trace['encounters']], ['b6'])
        self.assertEqual(trace['contactChecks'], 1)
        self.assertEqual({k: trace['screenRejections'][0][k] for k in ('reason', 'encounter', 'segment', 'optionRows')},
                         dict(reason='interval_reach_contradiction', encounter='b6', segment=[0, 2], optionRows=[avoid]))
        encounter = trace['preparedEncounters'][0]
        self.assertEqual((encounter['coveredPhases'], encounter['excludedFaces'], trace['droppedOptions'][0]['reason']),
                         ([dict(phase=[1, 'Y'], certainFaces=['X-'])], [dict(phase=[1, 'X'], face='X+')], 'duplicate'))
        self.assertEqual(trace['alternatives'][0]['solves'], [dict(problemHash='h1', status='feasible', reason=None)])
        self.assertEqual((routes['s']['repairOwner'], routes['s']['repair']), ('p', None))
        self.assertEqual(routes['s']['acceptedAlternative'], branch_rows)
        self.assertEqual(routes['s']['deferred'], 'Deferred to the next movement: B3 Z- at tick 3 phase Z '
                                                  "(its switch window runs past the program's end, after B2)")
        self.assertIsNone(routes['p']['deferred'])
        self.assertEqual((routes['c']['parent'], routes['c']['inheritedRows'], routes['c']['seededFacings']),
                         ('p', [dict(avoid, t2=2)], True))
        from tools.profiling.trace import render, stop_report
        requests = [dict(index=1, fingerprint='h1', status='feasible', workerStatus='Solve_Succeeded', seconds=.25)]
        relaxation = dict(screen=dict(solved=5, cacheHits=4, infeasible=1), candidate=dict(solved=7))
        report = dict(result=dict(best=None, termination='exhausted', elapsedSeconds=1., work=dict(solverCalls=1, workerLaunches=1),
                                  expandedPrefixes=2, searchState=state, interactionGate=dict(relaxation=relaxation)))
        markdown = render(report, requests, list(routes.values()), stop_report(state, requests), {})
        self.assertIn('Disk-relaxation pre-checks: 5 solved (4 more from cache), 1 proved infeasible.', markdown)
        self.assertIn('- Frame 0 → B2: 2 routes (2 feasible)\n  - Frame 1 → B3: 1 route (1 feasible), from route 0.1 (lands B2 t3)', markdown)
        self.assertIn('#### Movement: jumps at t0; lands B2 t3; no ceiling hit', markdown)
        self.assertIn('| 0.2 | feasible | 4 | -2.000 | Z ≤ -2.000 at t2 |', markdown)
        self.assertIn('| 1 | B6 sides t0-2 | Z ≤ -2.000 at t2 | interval reachability | empty Z interval at state 2 |', markdown)
        self.assertIn('| 1 | Z ≤ -2.000 at t2 | feasible | passed | request 1 feasible, IPOPT Solve_Succeeded, 0.25 s |', markdown)
        self.assertIn('Solver time for this movement: 0.25 s over 1 request.', markdown)
        self.assertIn('| B6: Z- then X- | input 2 (#1: -2.000); input 3 (#2: -2.100) | input 2 (#1: -2.000) | 1 |', markdown)
        self.assertIn('Kept: alternative #1.', markdown)
        self.assertIn('| b6 | 0-2 | 1X | 1 | X+ at 1X | none | none |', markdown)
        from tools.profiling.trace import rows_text
        self.assertEqual(rows_text([dict(mode='X', t1=1, cmp='GE', rhs=1.000001)], [('B6', 'X', 'GE', 1.), ('B7', 'X', 'GE', 1.)]),
                         'B6/B7: X ≥ 1.000 at t1')

    def test_node_tree_describes_each_node_and_groups_what_its_expansion_pruned(self):
        from tools.profiling.trace import branch_key, node_trace, render, stop_report
        low, high, lid = [0, 0, 0, 1, 1, 1], [2, 0, 0, 3, 1, 1], [0, 3, 0, 1, 4, 1]
        def land(t, face):
            return dict(offset=t, axis='Y', direction=-1, face=face, role='landing')
        def node(parent, status, end, jumps, events, cases=(), rows=(), repair=None):
            profile = dict(jump=[t in jumps for t in range(end)], contactEvents=events, caseEvents=list(cases),
                           positionConstraints=list(rows))
            return dict(status=status, parent=parent, depth=1, program=dict(movementUnits=[dict(end=end)], profile=profile),
                        **(dict(repairState=repair) if repair else {}))
        repair = dict(completed=[dict(branch=branch_key([]), rows=[], status='feasible', validationStatus='accepted',
                                      problemHashes=['h1'])],
                      attemptLog=[dict(status='feasible', problemHash='h1')])
        grind = (dict(case='grind', input=7, face='b3 under'),)
        outside = (dict(mode='X', t1=7, cmp='LE', rhs=-.3, name='grind:outside'),)
        ground = [land(0, 'b1'), land(1, 'b1'), land(2, 'b1'), land(5, 'b2'), land(6, 'b2')]
        nodes = dict(a=node('root', 'feasible', 6, {3}, ground[:4], repair=repair),
                     b=node('a', 'feasible', 8, {3, 7}, ground, grind, outside),
                     c=node('reserve', 'exhausted', 9, {3, 7}, ground+[land(8, 'b2')], grind, outside))
        # A node built from a held reserve belongs to the node holding it, as does a child queued from the reserve.
        continuation = dict(nodes=nodes, decisionParents=dict(reserve='b'),
                            pending=[dict(needsNodeSolve=True, decisionParent='reserve')], exclusions=[
            dict(node='a', proof=dict(reason='search_policy')), dict(node='root', proof=dict(reason='disk_control_relaxation_infeasible'))],
            takeoffCandidates=[dict(node='root', key='["ceiling", "b3"]', k=1, total=9, N=12, outcome='kept', nodes=['a']),
                                  dict(node='a', key='["step", "b2"]', k=None, total=None, N=None, outcome='unreached', nodes=[])],
            # Node a's held side variants: one restored behind its slack forward b, one promoted, one still waiting.
            sideVariants=[dict(node='a', child='s1', case='slab_boost', face='b2', side='X-', forwards=[['b', 'Z-']],
                               outcomes=dict(b='slack'), alternative='held'),
                          dict(node='a', child='s2', case='normal_step', face='b2', side='X+', forwards=[['b', 'Z-'], ['x', 'X-']],
                               outcomes=dict(b='tight', x='failed')),
                          dict(node='a', child='s3', case='slab_boost', face='b2', side='X+', forwards=[['b', 'Z-']])],
            alternatives=dict(held=dict(programs=[dict(decisionNode='s1')], restored=['s1'], next=1, watch=['b'], side=['b'])),
            # The frame start's ledger (its key when the start has no decision node) and node a's.
            ledger=dict(frameStart=[dict(node='a', source='faster_takeoff', **{'from': 'b1'}, face='b2', runTicks=3, ticks=14,
                                         jump=True, case='slab_boost', via='b4')],
                        a=[dict(node='b', source='ordinary', **{'from': 'b2'}, face='b2', runTicks=0, ticks=12, jump=True),
                           dict(node='q', source='faster_takeoff', **{'from': 'b2'}, face='b4', runTicks=2, ticks=2,
                                jump=False, case='normal_step', via='b4')]))
        frame = dict(id=3, goal=dict(kind='landing', face='b2'), parents=[dict(decisionNode='root')], goalRequest=dict(afterTick=0), records=[],
                     generation=dict(generated=9, screenedPrefixes=1, policyRejections=2, totalExpandedPrefixes=2,
                                     continuation=continuation))
        state = dict(dfs=dict(stack=[frame]))
        scene = dict(blocks=[dict(id=name, solidIndex=i) for i, name in enumerate(('b1', 'b2', 'b3', 'b4'))],
                     collisionScene=dict(solids=[low, high, lid, [0, 4, 0, 1, 5, 1]]))
        trees = node_trace(state, scene)
        requests = [dict(index=4, fingerprint='h1', status='feasible', workerStatus='Solved', backend='clarabel', seconds=.01)]
        report = dict(result=dict(best=None, termination='deadline', elapsedSeconds=1., work=dict(solverCalls=1, workerLaunches=0),
                                  expandedPrefixes=2, searchState=state, task=dict(scene=scene)))
        markdown = render(report, requests, [], stop_report(state, requests), trees)
        self.assertIn('| Block | X | Y | Z |\n|---|---|---|---|\n| B1 | [0, 1] | [0, 1] | [0, 1] |\n'
                      '| B2 | [2, 3] | [0, 1] | [0, 1] |\n| B3 | [0, 1] | [3, 4] | [0, 1] |\n| B4 | [0, 1] | [4, 5] | [0, 1] |', markdown)
        self.assertIn('Decision nodes solved: 3 (2 feasible, 1 no alternative survived (backtracks)). Prefixes generated: 9; '
                      'ruled out by the screens: 1; rejected by the search policy: 2 (1 when generated, 1 when taken from the '
                      'queue); expanded: 2; left unexpanded: 1.', markdown)
        # t6 follows t5's landing input, so it is a run tick; node 3.3 starts on the grind's landing input.
        self.assertIn('- node 3.1 (feasible, t0-5): runs 3 ticks on B1 (t0-2), jumps t3, lands on B2 t5\n'
                      '  - node 3.2 (feasible, t6-7): runs 1 tick on B2 (t6), jumps t7, grinds under B3 t7 from its X- '
                      'side\n    - node 3.3 (exhausted, t8-8): lands on B2 t8', markdown)
        self.assertIn('Solved children: node 3.1.\nChildren queued but not yet solved: 0.\nChildren pruned when generated: 1 disk '
                      'control relaxation.\nFaster take-offs: ceiling jump under B3 after 1 run tick, landing after 9 inputs '
                      '(bound 12) → node 3.1.\nBuilt from this arrival: 3 run ticks + slab boost via B4 onto B2 (14 ticks, '
                      'faster take-off, node 3.1 feasible).', markdown)
        self.assertIn('Solved children: node 3.3.\nChildren queued but not yet solved: 1.', markdown)
        self.assertIn('| 1 | no avoidance rows | feasible | accepted | request 4 feasible, Clarabel Solved, 0.01 s |', markdown)
        self.assertIn('Solved children: node 3.2.\nChildren queued but not yet solved: 0.\nChildren pruned when generated: 1 '
                      'search policy (time, hard-anchor latch '
                      'or minimum-run bound).\nFaster take-offs: no run count below the bound passed the screens: step-up '
                      'onto B2.\nBuilt from this arrival: jump onto B2 (12 ticks, node 3.2 feasible); 2 run ticks + step '
                      'onto B4 (2 ticks, faster take-off, not solved yet).\n\nSide variants:\n\n- slab boost onto B2 from '
                      'its X- side: reserved behind node 3.2 (its Z- '
                      "side row was slack); restored: node 3.2's branch died.\n- normal step onto B2 from its X+ side: promoted: "
                      "node 3.2's Z- side row was tight, an unsolved node failed.\n\n", markdown)

    def test_a_kept_over_or_under_side_is_named_by_its_passage_face(self):
        # Every side of a passage avoids its one hit face, which names it: the under side and the X side alike.
        from tools.profiling.trace import branch_key
        from tools.profiling.trace import node_trace
        under = dict(axis='Y', direction=-1, plane=1.2, bounds=[])
        beside = dict(axis='X', direction=-1, plane=-.3, bounds=[])
        repair = dict(incumbent=dict(rows=[]),
                      interactionChoices={branch_key([]): [dict(owner='b3 X-', segment=[0, 4], faces=[under, beside])]},
                      constraintGeneration=dict(encounterLog=[dict(owner='b3 X-', faces=['b3 X-'], segment=[0, 4],
                          possiblePhases=[], sides=[], coveredPhases=[], excludedFaces=[], verticalClear=[], uncertain=[])]))
        node = dict(status='feasible', parent='root', depth=1, repairState=repair,
                    program=dict(movementUnits=[dict(end=5)], profile=dict(jump=[True]+[False]*4, contactEvents=[],
                                                                           caseEvents=[], positionConstraints=[])))
        frame = dict(id=1, goal=dict(kind='landing', face='b2'), parents=[dict(decisionNode='root')],
                     goalRequest=dict(afterTick=0), records=[],
                     generation=dict(continuation=dict(nodes=dict(a=node), decisionParents={})))
        trees = node_trace(dict(dfs=dict(stack=[frame])))
        self.assertEqual(trees[1]['nodes'][0]['steps'],
                         'jumps t0, keeps to the under side of B3 X-, then the X- side of B3 X- (t0-4)')

    def test_case_steps_name_their_faces_and_wall_hits_their_face(self):
        from tools.profiling.trace import steps
        lower, higher, low = [0, 6, 0, 1, 6.5, 1], [0, 6, 1, 1, 7, 2], [0, 0, 0, 1, 6, 1]
        names = {tuple(lower): 'b13a', tuple(higher): 'b13b', tuple(low): 'b12'}
        def row(name, t, mode, cmp):
            return dict(name=name, t1=t, mode=mode, cmp=cmp, rhs=0.)
        def text(cases, rows, events=()):
            return steps(dict(jump=[False]*4, caseEvents=cases, positionConstraints=rows, contactEvents=list(events)), 0, names)
        blip = dict(case='blip', input=2, face='b13b', lowerFace='b13a')
        self.assertEqual(text([blip], [row('blip:wall_avoid', 2, 'Z', 'LE')]),
                         'lands on B13A and blips onto B13B t2 from its Z- side')
        # A wall hit names the face it meets: moving +Z meets the Z- face (a ladder event's boxes name the block).
        hit = dict(offset=1, axis='Z', direction=1, boxes=[higher], role='contact')
        self.assertEqual(text([], [], [hit]), "hits B13B's Z- face t1")
        self.assertEqual(text([], [], [dict(hit, face='b13b Z-')]), 'hits B13B Z- t1')
        slab = dict(case='slab_boost', input=1, face='b13b')
        self.assertEqual(text([slab], [row('case:outside', 1, 'X', 'GE')]), 'slab boost onto B13B t1 from its X+ side')
        self.assertEqual(text([slab], [row('case:outside', 1, 'X', 'GE'), row('ceiling_clear:b10+b9a', 1, 'X', 'GE')]),
                         'slab boost onto B13B t1 from its X+ side, keeping to the X+ side of ceiling B10+B9A')
        # A corner case passes the corner (X side before it, Z side after) and ends beside the block.
        corner = dict(case='corner_blip_up', input=2, face='b13b', lowerFace='b12')
        self.assertEqual(text([corner], [row('case:outside', 2, 'X', 'LE'), row('case:outside', 3, 'Z', 'LE'),
                                         row('case:cross_x', 3, 'X', 'GE')]),
                         "lands on B12 and corner blips up past B13B's X-Z- corner t2")

    def test_contact_region_items_and_chosen_rectangles_are_named(self):
        import json
        from tools.profiling.trace import family_sides, item_label, repair_trace
        options = [[dict(t1=6, mode=m, cmp=c, rhs=v, name='contact:region') for m, c, v in rows]
                   for rows in ([('X', 'GE', 728.7), ('X', 'LE', 729.7), ('Z', 'GE', -1095.3), ('Z', 'LE', -1092.7)],
                                [('X', 'GE', 729.7), ('X', 'LE', 730.3), ('Z', 'GE', -1093.7), ('Z', 'LE', -1092.7)])]
        item = dict(rows=options, role='contact_region', face='b7')
        self.assertEqual(item_label(item), ('b7 region', [6, 6]))
        walk_off = dict(rows=[[dict(t1=4, mode='X', cmp='GE', rhs=1.3, name='walk_off')]], role='walk_off', face='b2')
        self.assertEqual(item_label(walk_off), ('b2 walk-off', [4, 4]))
        trace = repair_trace(dict(constraintGeneration=dict(items=[item])))
        self.assertEqual(trace['contactRegions'], [dict(ticks=[6], face='b7', options=options)])
        from tools.profiling.trace import branch_key
        family = dict(points=[dict(keys=[branch_key(options[1])])])
        self.assertEqual(family_sides({}, {branch_key(options[1]): options[1]}, family, [item]), 'B7: X [729.700, 730.300] × Z [-1093.700, -1092.700]')


if __name__ == '__main__':
    unittest.main()
