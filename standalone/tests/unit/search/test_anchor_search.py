import copy
import itertools
import json
import os
import time
import unittest
from unittest.mock import patch

from parkour_solver.movement.program import empty_program
from parkour_solver.movement.settings import movement_settings
from parkour_solver.search.frontier import persistent_programs
from parkour_solver.search.anchors.policy import local_counts, transfer_structure
from parkour_solver.search.feasibility import meaningful_choice
from parkour_solver.search.application import run
from tests.support.checkpoint_guidance import flat_scene
from tests.support.repair_resume import route, outcome, VERTICAL
from parkour_solver.search.repair import solve_contact_branches


class AnchorSearchTests(unittest.TestCase):
    def frontier(self, evaluator, *, continuation=None, report=None, limit=15, latched=None):
        s=flat_scene()
        cfg=dict(movement_settings(s),maxPrefixes=limit,maxInputs=60)
        return persistent_programs(s,settings=cfg,report=report if report is not None else {},
            continuation=continuation,threshold=0.,node_evaluator=evaluator,
            program_filter=lambda p:local_counts(p)['R']<=2 and (not latched or not latched() or
                transfer_structure(s,p,0,'start','goal',complete=p['terminalSupport']=='goal')['valid']),
            policy_context=dict(version=1,span=0),deadline=time.monotonic()+3,context_adapter=lambda c:c.update(interactionGate=None))

    def test_take_pops_the_smallest_key_with_list_order_breaking_ties(self):
        from parkour_solver.search.frontier import take_first
        def key(p,identity):return (p['T'],-p['J'],identity)
        for items,expected in (([dict(T=3,J=1,id='a'),dict(T=2,J=1,id='z'),dict(T=2,J=2,id='y'),dict(T=2,J=2,id='b')],'y'),
                               ([dict(T=5,J=0,id='q'),dict(T=4,J=0,id='p')],'p'),
                               ([dict(T=1,J=0,id='same'),dict(T=1,J=0,id='same',copy=True)],None)):
            queue=list(items)
            taken=take_first(queue,key)
            self.assertIs(taken,items[0] if expected is None else next(p for p in items if p['id']==expected))
            self.assertEqual(len(queue),len(items)-1)

    def test_held_alternatives_restore_one_at_a_time_when_their_branch_dies(self):
        from parkour_solver.search.frontier import restore_alternatives
        def node(name):return dict(decisionNode=name)
        def fresh(**fields):
            state=dict(pending=[],ready=[],expansion=None,nodeInFlight=None,succeededNodes=[],
                decisionParents={'N':'P','c':'N','g':'c','a0':'P','a1':'P','x':'a0'},
                alternatives={'N':dict(programs=[node('a0'),node('a1')],restored=[],next=0)})
            state.update(fields)
            return state
        state=fresh(pending=[node('g')])
        self.assertFalse(restore_alternatives(state))
        self.assertFalse(restore_alternatives(fresh(),extra_live=[node('c')]))
        self.assertFalse(restore_alternatives(fresh(succeededNodes=['N'])))
        state['pending']=[]
        self.assertTrue(restore_alternatives(state))
        self.assertEqual(state['pending'],[node('a0')])
        # The restored alternative's own subtree keeps the next one held, also across a saved resume.
        state=json.loads(json.dumps(state))
        state['pending']=[node('x')]
        self.assertFalse(restore_alternatives(state))
        state['pending']=[]
        self.assertTrue(restore_alternatives(state))
        self.assertEqual(state['pending'],[node('a1')])
        state['pending']=[]
        self.assertFalse(restore_alternatives(state))
        self.assertEqual(state['alternatives']['N'],dict(programs=[node('a0'),node('a1')],restored=['a0','a1'],next=2))

    def test_watched_alternatives_wait_for_every_watched_branch(self):
        from parkour_solver.search.frontier import restore_alternatives
        def node(name):return dict(decisionNode=name)
        def fresh(**fields):
            state=dict(pending=[],ready=[],expansion=None,nodeInFlight=None,succeededNodes=[],
                decisionParents={'R':'P','o1':'P','o2':'P','c':'o2'},
                alternatives={'R':dict(programs=[node('R')],restored=[],next=0,watch=['o1','o2'])})
            state.update(fields)
            return state
        self.assertFalse(restore_alternatives(fresh(pending=[node('o1')])))
        self.assertFalse(restore_alternatives(fresh(ready=[node('c')])))
        self.assertFalse(restore_alternatives(fresh(succeededNodes=['o2','P'])))
        # The parent P staying alive through other children does not hold the reserve back.
        state=fresh(pending=[node('P')])
        self.assertTrue(restore_alternatives(state))
        self.assertEqual(state['pending'],[node('P'),node('R')])

    def test_an_unreleased_reserve_keeps_its_node_from_being_exhausted(self):
        # The search passes its reserves as markers at the node that reserved them (user, 2026-11-24).
        from parkour_solver.search.frontier import restore_alternatives
        def node(name):return dict(decisionNode=name)
        def fresh(**fields):
            state=dict(pending=[],ready=[],expansion=None,nodeInFlight=None,succeededNodes=[],
                decisionParents={'N':'P','c':'N'},
                alternatives={'hop':dict(programs=[node('hop')],restored=[],next=0,watch=['N'])})
            state.update(fields)
            return state
        self.assertFalse(restore_alternatives(fresh(),extra_live=[node('N')]))
        self.assertFalse(restore_alternatives(fresh(),extra_live=[node('c')]))
        state=fresh()
        self.assertTrue(restore_alternatives(state,extra_live=[node('P')]))
        self.assertEqual(state['pending'],[node('hop')])

    def test_alternatives_held_on_one_node_come_back_in_queue_priority_order(self):
        from parkour_solver.search.frontier import restore_alternatives
        def node(name, T):return dict(decisionNode=name,T=T)
        state=dict(pending=[],ready=[],expansion=None,nodeInFlight=None,succeededNodes=[],
            decisionParents={'long':'P','short':'P'},
            alternatives={'long':dict(programs=[node('long',12)],restored=[],next=0,watch=['P']),
                          'short':dict(programs=[node('short',2)],restored=[],next=0,watch=['P'])})
        self.assertTrue(restore_alternatives(state,key=lambda p,identity:(p['T'],identity)))
        self.assertEqual(state['pending'],[node('short',2)])

    def test_an_alternative_held_at_the_frame_start_waits_for_the_whole_frame(self):
        from parkour_solver.search.frontier import FRAME_START, restore_alternatives
        def node(name):return dict(decisionNode=name)
        def fresh(**fields):
            state=dict(pending=[],ready=[],expansion=None,nodeInFlight=None,succeededNodes=[],decisionParents={'c':None},
                alternatives={'hop':dict(programs=[node('hop')],restored=[],next=0,watch=[FRAME_START])})
            state.update(fields)
            return state
        self.assertFalse(restore_alternatives(fresh(pending=[node('c')])))
        self.assertFalse(restore_alternatives(fresh(pending=[node(None)])))
        self.assertFalse(restore_alternatives(fresh(),extra_live=[node(FRAME_START)]))
        self.assertFalse(restore_alternatives(fresh(succeededNodes=[FRAME_START])))
        state=fresh()
        self.assertTrue(restore_alternatives(state))
        self.assertEqual(state['pending'],[node('hop')])

    def test_frontier_restores_a_held_alternative_after_the_winner_subtree_is_rejected(self):
        calls=[]
        def evaluate(p,nodes,forced):
            calls.append(p['decisionParent'])
            if not calls[1:]:
                held=copy.deepcopy(p);held.pop('needsNodeSolve',None)
                # A held alternative differs from the winner in its retained rows.
                held['profile']['positionConstraints'].append(dict(mode='X',t1=1,cmp='GE',rhs=-1e6,name='held'))
                held['profile'].get('constraintOwners',[]).append(0)
                held.update(decisionNode='held:0',alternativeOf=p['decisionNode'])
                return dict(status='feasible',program=p,alternatives=[held])
            return dict(status='oracle_rejected' if p['decisionParent']!='held:0' else 'feasible',program=p)
        report={}
        source=self.frontier(evaluate,report=report,limit=30)
        try:list(source)
        finally:source.close()
        held=report['continuation']['alternatives']
        winner,=held
        self.assertEqual(held[winner]['restored'],['held:0'])
        self.assertIn('held:0',calls)

    def test_multiple_same_block_jumps_generated_and_no_solve_for_run_ticks(self):
        calls=[]
        def evaluate(p,nodes,forced):
            calls.append(copy.deepcopy(p))
            return dict(status='feasible',program=p)
        source=self.frontier(evaluate,limit=30)
        try:
            programs=list(source)
        finally:source.close()
        self.assertTrue(any(local_counts(p)['J']>=2 for p in calls))
        self.assertTrue(programs)
        # Run ticks can construct longer preparations but never dispatch by themselves.
        self.assertTrue(all(local_counts(p)['J']>=1 for p in calls))
        self.assertTrue(all(p['decisionDepth']>=1 for p in calls))

    def test_every_pruned_child_names_the_node_whose_expansion_generated_it(self):
        expanded=[None];report={}
        def evaluate(p,nodes,forced):
            expanded.append(p['decisionNode'])
            return dict(status='feasible',program=p)
        source=self.frontier(evaluate,report=report,limit=30)
        try:list(source)
        finally:source.close()
        state=report['continuation']
        rejected=[x for x in state['exclusions'] if x['proof']['reason']=='search_policy']
        # A fixed filter (at most two run ticks) rejects children only as they are generated; the root has no decision node.
        self.assertEqual(len(rejected),state['policyRejections'])
        self.assertTrue(rejected)
        self.assertTrue({x['node'] for x in state['exclusions']}<=set(expanded))

    def test_rejected_child_preserves_parent_and_other_children(self):
        queried=[];report={}
        def evaluate(p,nodes,forced):
            queried.append((p['decisionNode'],p['decisionParent']))
            return dict(status='oracle_rejected',program=p)
        source=self.frontier(evaluate,report=report,limit=4)
        try:programs=list(source)
        finally:source.close()
        self.assertGreater(len(queried),1)
        self.assertTrue(programs,'Rejected local-hop child swallowed the direct goal sibling')
        self.assertNotIn('status',report['continuation']['pending'][0] if report['continuation']['pending'] else {})

    def test_an_unresolved_branch_is_an_infeasible_completion(self):
        from parkour_solver.search.feasibility import outcome, policy_spec
        from parkour_solver.search.repair_state import branch_key
        policy=policy_spec(dict(oracleRejection=True))
        unknown=dict(rows=[],passages=[],hits=[],cause='uncertain_interactions')
        rejected=dict(branch='another branch',oracleRejected=True)
        repair=dict(unresolved=[unknown],completed=[dict(branch=branch_key([],[],[]),oracleRejected=False),rejected],pending=[],
                    constraintGeneration=dict(exhausted=True))
        self.assertEqual(outcome(dict(repairState=repair),'m',policy)['status'],'oracle_rejected')
        self.assertEqual(outcome(dict(repairState=dict(repair,completed=[])),'m',policy)['status'],'oracle_rejected')
        # A branch with other runnable work left is not decided yet.
        self.assertEqual(outcome(dict(repairState=dict(repair,pending=[dict(next='work')])),'m',policy)['status'],'suspended')

    def test_learned_latch_and_resume_keep_source_setup_hops_in_the_actual_source(self):
        report={};latched=False;calls=[]
        def evaluate(p,nodes,forced):
            calls.append(copy.deepcopy(p))
            return dict(status='feasible',program=p)
        source=self.frontier(evaluate,report=report,latched=lambda:latched)
        first=next(source);source.close()
        self.assertEqual(local_counts(first)['J'],1)
        latched=True
        saved=json.loads(json.dumps(report['continuation']))
        resumed=self.frontier(evaluate,report={},continuation=saved,limit=30,latched=lambda:latched)
        try:programs=list(resumed)
        finally:resumed.close()
        self.assertTrue(any(local_counts(p)['J']>=2 for p in programs))
        self.assertTrue(any(p['terminalSupport']=='start' and local_counts(p)['J']>=1 for p in calls))

    def test_suspended_exact_child_resumes_same_choice_before_siblings(self):
        calls=[];report={}
        def suspend(p,nodes,forced):
            calls.append(p['decisionNode']);p['repairState']=dict(marker='unfinished')
            return dict(status='suspended',program=p)
        source=self.frontier(suspend,report=report)
        try:list(source)
        finally:source.close()
        saved=json.loads(json.dumps(report['continuation']))
        self.assertEqual(saved['nodeInFlight']['repairState']['marker'],'unfinished')
        def resume(p,nodes,forced):
            self.assertEqual(p['decisionNode'],calls[0])
            self.assertEqual(p['repairState']['marker'],'unfinished')
            return dict(status='suspended',program=p)
        source=self.frontier(resume,continuation=saved,report={})
        try:list(source)
        finally:source.close()

    def test_stop_policy_keeps_native_validation_and_cannot_reuse_polished_context(self):
        requested=[]
        def solve(request,*args,**kwargs):
            requested.append(kwargs['stop_on_feasible']);return outcome()
        def invoke(**options):
            with patch('parkour_solver.search.repair.find_route',side_effect=solve), \
                 patch('parkour_solver.search.repair.validate_vertical_schedule',return_value=VERTICAL):
                return solve_contact_branches(route(),[],[],object(),seconds=1,candidate_seconds=.1,retries=0,
                    optimize_goal=True,rank_equal_cost=False,
                    candidate_filter=lambda *a:dict(accepted=True),**options)
        first=invoke(stop_on_feasible=True)
        second=invoke(stop_on_feasible=False,resume_state=first['repairState'])
        self.assertEqual(requested,[True,False])
        self.assertFalse(second['repairResume']['compatible'])

    def test_a_relaxed_repair_state_never_resumes_under_ipopt(self):
        from parkour_solver.search.feasibility import policy_spec
        def invoke(backend,resume_state=None):
            scope=dict(solvePolicy=policy_spec(dict(numerical=backend)))
            with patch('parkour_solver.search.repair.find_route',return_value=outcome()), \
                 patch('parkour_solver.search.repair.validate_vertical_schedule',return_value=VERTICAL):
                return solve_contact_branches(route(),[],[],object(),seconds=1,candidate_seconds=.1,retries=0,
                    repair_scope=scope,candidate_filter=lambda *a:dict(accepted=True),resume_state=resume_state)
        relaxed=invoke('relaxed')
        self.assertTrue(invoke('relaxed',relaxed['repairState'])['repairResume']['compatible'])
        self.assertFalse(invoke('ipopt',relaxed['repairState'])['repairResume']['compatible'])
        self.assertFalse(invoke('relaxed_pipeline',relaxed['repairState'])['repairResume']['compatible'])
        with self.assertRaises(ValueError):
            policy_spec(dict(numerical='gurobi'))

    def test_completed_oracle_rejects_only_selected_model_and_limits_stay_pending(self):
        def invoke(worker_status,termination='worker_finished'):
            response=dict(status='unknown',best=None,termination='search_exhausted',attempts=[dict(diagnostics=[
                dict(status='unknown',termination=termination,workerStatus=worker_status)])])
            with patch('parkour_solver.search.repair.find_route',return_value=response):
                return solve_contact_branches(route(),[],[],object(),seconds=1,candidate_seconds=.1,retries=0,
                    oracle_rejection=True)
        rejected=invoke('Infeasible_Problem_Detected')['repairState']
        limited=invoke('Maximum_CpuTime_Exceeded')['repairState']
        self.assertTrue(rejected['completed'][0]['oracleRejected'])
        self.assertEqual(rejected['unresolved'],[])
        self.assertFalse(limited['completed'][0]['oracleRejected'])
        self.assertEqual(len(limited['unresolved']),1)
        # Every unsolved relaxed request is an infeasible verdict, a primal-infeasible one or not.
        for status in ('PrimalInfeasible','NumericalError','MaxIterations'):
            self.assertTrue(invoke(status,'disk_finished')['repairState']['completed'][0]['oracleRejected'],status)
        # So is a relaxed point the scalar validator rejects.
        self.assertTrue(invoke('Solved','disk_rejected')['repairState']['completed'][0]['oracleRejected'])

    def test_pre_solve_proofs_complete_an_alternative_without_ipopt(self):
        from parkour_solver.search.feasibility import outcome, policy_spec
        certificate=dict(reason='disk_control_relaxation_infeasible')
        def invoke(termination):
            response=dict(status='unknown',best=None,termination=termination,
                          attempts=[dict(status='blocked',certificate=certificate)])
            with patch('parkour_solver.search.repair.find_route',return_value=response):
                return solve_contact_branches(route(),[],[],object(),seconds=1,candidate_seconds=.1,retries=0,
                    oracle_rejection=True)
        proven=invoke('search_exhausted')
        completed,=proven['repairState']['completed']
        self.assertEqual((completed['proven'],completed['oracleRejected'],completed['certificates']),(True,False,[certificate]))
        self.assertEqual(proven['repairState']['unresolved'],[])
        policy=policy_spec(dict(purpose='node',oracleRejection=True),first_witness=True)
        self.assertEqual(outcome(proven,'model',policy)['status'],'oracle_rejected')
        interrupted=invoke('deadline')['repairState']
        self.assertFalse(interrupted['completed'][0]['proven'])
        self.assertEqual(len(interrupted['unresolved']),1)

    def test_actual_landing_clock_binds_before_unused_suffix_and_drops_owned_future_rows(self):
        from parkour_solver.movement.normal import event_choice
        from parkour_solver.movement.program import boundary_state
        from parkour_solver.movement.contact_combinations import expanded_face
        s=flat_scene();root=empty_program(s['initial'],threshold=0.);root['terminalSupport']='start'
        goal=next(b for b in s['blocks'] if b['id']=='goal')
        box=s['collisionScene']['solids'][goal['solidIndex']]
        choice=event_choice(dict(threshold=0.),'normal',boundary_state(root),13,jumping=True,
            vertical=[dict(state=12,plane=1.,direction=-1)],
            finite=[dict(offset=11,axis='Y',direction=-1,boxes=[box],surface=None,regions=[expanded_face(box,1,1,1e-6)])],
            constraints=[dict(mode='X',t1=13,cmp='GE',rhs=100.,name='future-owned')])
        # The future row belongs to a later event, not the achieved landing.
        choice['profile']['constraintOwners']=[13]
        report={}
        with patch('parkour_solver.search.frontier.generate_choices',return_value=iter([choice])):
            source=persistent_programs(s,settings=movement_settings(s),report=report,initial_programs=[root],
                threshold=0.,node_evaluator=lambda *a:self.fail('Arrival should use mandatory anchor solve'),
                policy_context=dict(version=1),deadline=time.monotonic()+2)
            p=next(source);source.close()
        self.assertEqual(p['profile']['duration'],12)
        self.assertEqual(p['terminalSupport'],'goal')
        self.assertEqual(p['profile']['positionConstraints'],[])


def step_scene():
    # The goal is one block higher than the start: only a jump reaches it.
    from parkour_solver.scene.normalize import prepare_scene
    return prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-5,-10,20,12,10],
        initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
        startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
        blocks=[dict(id='start', boxes=[[-2,0,-2,3,1,2]]), dict(id='goal', boxes=[[5,1,-1,6,2,1]])],
        movementSearch=dict(types=['normal'], maxInputs=40)))


def ceiling_scene(low=1.5, lid=None, ledge=None):
    # From start (top 2): low is a run-off whose roof underside is 2 above it (a grind from low); goal is a jump.
    from parkour_solver.scene.normalize import prepare_scene
    blocks=[dict(id='start', boxes=[[0,1,0,2,2,2]]), dict(id='low', boxes=[[2,low-1,0,3,low,4]]),
            dict(id='roof', boxes=[[2,low+2,2,3,low+3,4]]), dict(id='goal', boxes=[[6,2,0,7,3,2]])]
    if lid is not None:
        blocks.append(dict(id='lid', boxes=[[0,lid,0,1,lid+1,1]]))
    if ledge is not None:
        blocks.append(dict(id='ledge', boxes=[[2,1,0,3,ledge,2]]))
    return prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-8,-10,20,12,10],
        initial=dict(position=[1,2,1], velocity=[0,-.0784000015258789,0], yaw=-90),
        startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
        blocks=blocks, movementSearch=dict(types=['normal','ceiling'], maxInputs=40)))


def covered_scene(lid):
    # lid covers all of start (top 2), so start's jumps hit it; low is flush with start and half a block lower.
    from parkour_solver.scene.normalize import prepare_scene
    blocks=[dict(id='start', boxes=[[0,1,0,1.5,2,2]]), dict(id='lid', boxes=[[0,lid,0,1.5,lid+1,2]]),
            dict(id='low', boxes=[[1.5,.5,-1,4,1.5,3]]), dict(id='goal', boxes=[[9,2,0,10,3,2]])]
    return prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-8,-10,20,12,10],
        initial=dict(position=[1,2,1], velocity=[0,-.0784000015258789,0], yaw=-90),
        startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
        blocks=blocks, movementSearch=dict(types=['normal','ceiling'], maxInputs=40)))


def step_up_scene(goal=2):
    # slab is half a block above start and flush with it: a walking step-up, or a slab boost.
    from parkour_solver.scene.normalize import prepare_scene
    return prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-5,-10,20,12,10],
        initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
        startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
        blocks=[dict(id='start', boxes=[[-2,0,-2,3,1,2]]), dict(id='slab', boxes=[[3,0,-2,4,1.5,2]]),
                dict(id='goal', boxes=[[6,goal-1,-1,7,goal,1]])], movementSearch=dict(types=['normal','stepping'], maxInputs=40)))


class MinimumRunTickTests(unittest.TestCase):
    def frontier(self, *, screen=None, ordinary=True, continuation=None, live=(), report=None, scene=None,
                 policy=True, keep_emitted=False, initial=None, fits=lambda decision,landing:None,
                 back=lambda decision,landing:landing.get('terminalSupport')==decision.get('terminalSupport')):
        from parkour_solver.movement.program import boundary_state
        from parkour_solver.reachability.service import face_table
        from parkour_solver.search.anchors.policy import advantageous_candidates, advantageous_targets, next_anchor, terminal_face
        s=scene or step_scene()
        upcoming=lambda p:next_anchor(s,p,[],'goal')
        traces={}
        run_policy=dict(ordinary=lambda p:ordinary and boundary_state(p)['onGround'],
                        targets=lambda b,c:advantageous_targets(s,b,c,upcoming(b)),
                        candidates=lambda p:advantageous_candidates(s,lambda o:face_table(s,o,traces),terminal_face(s,p),
                            p['profile']['position'][-1],upcoming(p),movement_settings(s)['types'],0.),
                        next=upcoming,face=lambda p:terminal_face(s,p),back=back,fits=fits)
        report=report if report is not None else {}
        source=persistent_programs(s,settings=dict(movement_settings(s),maxPrefixes=1),report=report,
            continuation=continuation,initial_programs=initial,threshold=0.,node_evaluator=lambda p,n,x:dict(status='feasible',program=p),
            policy_context=dict(version=1,span=0),deadline=time.monotonic()+20,screen=screen,
            context_adapter=lambda c:c.update(interactionGate=None),run_policy=run_policy if policy else None,
            live_programs=lambda:list(live)+(emitted if keep_emitted else []))
        emitted=[]
        try:
            for program in source:emitted.append(program)
            return emitted,report['continuation']
        finally:source.close()

    @staticmethod
    def runs(programs):
        return sorted(local_counts(p)['R'] for p in programs)

    @staticmethod
    def reserves(state, node=None):
        # Waiting reserves registered for the root decision (its node is None): (kind, entry key or scan target, start).
        found=[]
        for h in state['alternatives'].values():
            search=h['programs'][0].get('minimumRunSearch')
            if search and search['node']==node and h['next']<len(h['programs']):
                held=[search] if 'entry' in search else search.get('entries',[dict(entry=dict(key=search.get('target')),start=search.get('start'))])
                found.extend((search['kind'],h['entry']['key'],h['start']) for h in held)
        return sorted(found,key=str)

    @staticmethod
    def candidates(state, outcome=None, key=None):
        return [(r['key'],r['k'],r['outcome']) for r in state['minimumRunCandidates']
                if r['node'] is None and outcome in (None,r['outcome']) and key in (None,r['key'])]

    @staticmethod
    def without(state, dead):
        # The saved state with every pending program that `dead` selects removed: their branches died.
        saved=json.loads(json.dumps(state))
        saved['pending']=[p for p in saved['pending'] if not dead(p)]
        return saved

    @staticmethod
    def late(minimum):
        # A screen that rules out goal arrivals with fewer than `minimum` run ticks.
        return lambda p:dict(reason='late') if p['terminalSupport']=='goal' and local_counts(p)['R']<minimum else None

    @staticmethod
    def landings(s, program, screen=None):
        # {block: duration} of the earliest landing on each block among the generators' choices after program that pass screen.
        from parkour_solver.movement.generation import generate_choices
        from parkour_solver.movement.program import append_choice, boundary_state
        settings=movement_settings(s)
        context=dict(mode='open',scene=s,program=program,state=boundary_state(program),interactionGate=None,threshold=0.,
                     maxInputs=settings['maxInputs']-program['profile']['duration'],maxEntryInputs=settings['maxEntryInputs'])
        found={}
        for kind in settings['types']:
            for choice in generate_choices(kind,context):
                child=append_choice(program,choice,max_inputs=settings['maxInputs'])
                if (child is not None and child['profile']['grounded'][-1] and child.get('terminalSupport')
                        and (screen is None or screen(child) is None)):
                    found[child['terminalSupport']]=min(found.get(child['terminalSupport'],child['profile']['duration']),
                                                        child['profile']['duration'])
        return found

    @staticmethod
    def hits(p):
        return any(e.get('role')=='ceiling' for e in p['profile'].get('contactEvents',[]))

    def test_a_jump_now_landing_on_the_launch_face_sets_no_n(self):
        from parkour_solver.movement.generation import generate_choices
        from parkour_solver.movement.program import append_choice, boundary_state
        from parkour_solver.scene.normalize import prepare_scene
        # pad and rest make one face. Landings on start and goal are screened out, so the only jump-now landings are on
        # the launch face and there is no N: run counts are scanned instead.
        s=prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-5,-10,20,12,10],
            initial=dict(position=[.5,1,.5], velocity=[0,-.0784000015258789,0], yaw=-90),
            startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
            blocks=[dict(id='start', boxes=[[0,0,0,1,1,1]]), dict(id='pad', boxes=[[2,0,0,3,1,1]]),
                    dict(id='rest', boxes=[[3,0,0,4,1,1]]), dict(id='goal', boxes=[[12,0,0,13,1,1]])],
            movementSearch=dict(types=['normal'], maxInputs=40)))
        root=empty_program(s['initial'],threshold=0.);root['terminalSupport']='start'
        context=dict(mode='open',scene=s,program=root,state=boundary_state(root),interactionGate=None,threshold=0.,maxInputs=40,maxEntryInputs=40)
        decision=next(child for c in generate_choices('normal',context) for child in [append_choice(root,c,max_inputs=40)]
                      if child is not None and child['profile']['grounded'][-1] and child.get('terminalSupport')=='pad+rest')
        self.assertIn('pad+rest',self.landings(s,decision))
        emitted,state=self.frontier(scene=s,initial=[decision],
                                    screen=lambda p:dict(reason='off') if p.get('terminalSupport') in ('start','goal') else None)
        self.assertEqual({json.loads(key)[0] for key,_,_ in self.candidates(state)},{'scan'})

    def test_jump_now_reaching_the_next_anchor_queues_no_run_ticks(self):
        emitted,state=self.frontier()
        self.assertEqual((self.runs(emitted),self.runs(state['pending'])),([0],[0]))
        # N is the jump-now arrival; a run-up jump cannot beat it and the next anchor is never widened past.
        self.assertEqual((self.reserves(state),self.candidates(state)),([],[]))
        emitted,state=self.frontier(policy=False)
        self.assertIn(1,self.runs(state['pending']))

    def test_a_jump_back_onto_its_face_that_does_not_fit_waits_for_every_other_branch_of_its_decision(self):
        # The stand-in face test: a landing back on the decision's support block is on its face.
        held=lambda decision,landing:dict(room=1.,jump=2.,fits=False,face='start')
        key='["same_face", "start"]'
        hops=lambda programs:[p['decisionNode'] for p in programs if p.get('terminalSupport')=='start' and local_counts(p)['J']]
        self.assertTrue(hops(self.frontier()[1]['pending']))
        # While the arrival on goal is alive the hop back onto start is held, not queued.
        emitted,state=self.frontier(fits=held,keep_emitted=True)
        self.assertEqual((self.runs(emitted),hops(state['pending'])),([0],[]))
        (entry,)=[r for r in state['minimumRunCandidates'] if r['key']==key]
        self.assertEqual((entry['outcome'],entry['room'],entry['jump'],entry['k']),('held',1.,2.,0))
        # Once it died, the hop is restored.
        emitted,state=self.frontier(fits=held)
        self.assertEqual(hops(state['pending']),entry['nodes'])
        # A run-tick reserve restored in the same pass keeps it waiting.
        emitted,state=self.frontier(fits=held,screen=self.late(3))
        self.assertEqual(self.runs(emitted),[3])
        self.assertEqual([(p['minimumRunSearch']['kind'],p['minimumRunSearch']['start']) for p in state['pending']],[('scan',4)])
        # With nothing else below its decision it is held all the same and comes back at the next restore.
        emitted,state=self.frontier(fits=held,screen=lambda p:None if p.get('terminalSupport')=='start' else dict(reason='elsewhere'))
        self.assertEqual((emitted,hops(state['pending'])),([],entry['nodes']))
        self.assertEqual([r['outcome'] for r in state['minimumRunCandidates'] if r['key']==key],['held'])

    def test_without_n_the_first_screened_run_count_is_queued_and_the_next_restored_when_it_dies(self):
        emitted,state=self.frontier(screen=self.late(3))
        self.assertEqual(self.runs(emitted),[3])
        self.assertEqual(self.runs(state['pending']),[0])
        self.assertEqual(self.reserves(state),[('scan','next',4)])
        scan=[r for r in state['minimumRunCandidates'] if r['key']=='["scan", "next"]']
        self.assertEqual([(r['k'],r['N']) for r in scan],[(3,emitted[0]['profile']['duration'])])
        saved=json.loads(json.dumps(state))
        # While the 3-tick arrival is alive the reserve waits and the queued hop is expanded instead.
        again,alive=self.frontier(screen=self.late(3),continuation=saved,live=emitted)
        self.assertEqual(self.reserves(alive),[('scan','next',4)])
        self.assertTrue(again)
        self.assertTrue(all(local_counts(p)['J']==2 for p in again))
        again,state=self.frontier(screen=self.late(3),continuation=saved)
        self.assertEqual(self.runs(again),[4])
        self.assertEqual(self.reserves(state),[('scan','next',5)])

    def test_scan_counts_a_walk_off_input_as_a_run_tick(self):
        from parkour_solver.scene.normalize import prepare_scene
        # goal is flush with start and one lower; with every jump screened out there is no N and the scan keeps a run-off.
        s=prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-6,-10,20,12,10],
            initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
            startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
            blocks=[dict(id='start', boxes=[[-2,0,-2,1,1,2]]), dict(id='goal', boxes=[[1,-1,-2,4,0,2]])],
            movementSearch=dict(types=['normal'], maxInputs=30)))
        emitted,state=self.frontier(scene=s,screen=lambda p:dict(reason='jump') if any(p['profile']['jump']) else None)
        (scan,)=[r for r in state['minimumRunCandidates'] if r['key']=='["scan", "next"]']
        (child,)=[p for p in emitted+state['pending'] if p.get('decisionNode')==scan['nodes'][0]]
        self.assertEqual(local_counts(child)['J'],0)
        self.assertEqual((scan['k'],scan['A'],scan['N']),
                         (local_counts(child)['R'],local_counts(child)['A'],child['profile']['duration']))

    def test_no_run_option_or_reserve_past_the_cap(self):
        from parkour_solver.movement.normal import MAX_ADVANTAGEOUS_RUN_TICKS
        emitted,state=self.frontier(screen=self.late(MAX_ADVANTAGEOUS_RUN_TICKS+1))
        self.assertEqual((emitted,self.runs(state['pending']),self.reserves(state)),([],[0],[]))
        emitted,state=self.frontier(screen=self.late(MAX_ADVANTAGEOUS_RUN_TICKS))
        self.assertEqual((self.runs(emitted),self.reserves(state)),([MAX_ADVANTAGEOUS_RUN_TICKS],[]))

    def test_turnaround_decision_generates_run_ticks_as_before(self):
        from parkour_solver.movement.program import program_search_key
        keys=lambda programs:sorted(program_search_key(p) for p in programs)
        turned,state=self.frontier(ordinary=False)
        plain,before=self.frontier(policy=False)
        self.assertEqual((keys(turned),keys(state['pending'])),(keys(plain),keys(before['pending'])))
        self.assertEqual(state['alternatives'],{})

    def test_runoff_onto_the_block_n_lands_on_is_queued_when_it_lands_first(self):
        from parkour_solver.scene.normalize import prepare_scene
        # middle is flush with start and one lower; jumping now lands on it (N) slower than running off it,
        # although the run-off plus the jump to goal takes longer than N.
        s=prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-6,-10,20,12,10],
            initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
            startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
            blocks=[dict(id='start', boxes=[[-2,0,-2,1,1,2]]), dict(id='middle', boxes=[[1,-1,-2,4,0,2]]),
                    dict(id='goal', boxes=[[6,-1,-1,7,0,1]])], movementSearch=dict(types=['normal'], maxInputs=30)))
        emitted,state=self.frontier(scene=s)
        jumped=min(p['profile']['duration'] for p in state['pending'] if p['terminalSupport']=='middle' and local_counts(p)['J'])
        runoffs=[p['profile']['duration'] for p in state['pending'] if p['terminalSupport']=='middle' and not local_counts(p)['J']]
        self.assertTrue(runoffs)
        self.assertLess(max(runoffs),jumped)
        # Without a reachability gate in this test a run-off onto goal is built too; middle is the point.
        self.assertIn(('["landing", "middle"]',jumped),{(r['key'],r['N']) for r in state['minimumRunCandidates'] if r['outcome']=='kept'})

    def test_runoff_competes_with_the_jump_onto_the_same_block_not_n(self):
        from parkour_solver.reachability import service
        s=ceiling_scene(-2.)
        key='["landing", "low"]'
        lands=lambda state,jump:sorted((local_counts(p)['R'],p['profile']['duration']) for p in state['pending']
                                       if p['terminalSupport']=='low' and bool(local_counts(p)['J'])==jump)
        emitted,state=self.frontier(scene=s)
        N=min(p['profile']['duration'] for p in emitted)
        (_,jumped),=lands(state,True)
        # Falling onto deep low takes longer than N but less than jumping onto it: walked off at once (R 1).
        (_,fell),=lands(state,False)
        self.assertEqual(lands(state,False),[(1,fell)])
        self.assertLess(N,fell)
        self.assertEqual([(r['k'],r['N']) for r in state['minimumRunCandidates'] if r['key']==key],[(1,jumped)])
        self.assertEqual(self.reserves(state),[])
        # When no run-off lands on low before a jump would, none is queued and nothing is held.
        late=lambda p:dict(reason='late') if p['terminalSupport']=='low' and not local_counts(p)['J'] else None
        emitted,state=self.frontier(scene=s,screen=late)
        self.assertEqual((lands(state,False),self.candidates(state,key=key),self.reserves(state)),([],[(key,None,'unreached')],[]))
        # A block no jump-now reaches is not run off onto either.
        allowed=service.bounds_allowed
        def unjumpable(context, bounds, tick, *, label, jumping=False, **options):
            return not (jumping and label.get('owner')=='low') and allowed(context,bounds,tick,label=label,jumping=jumping,**options)
        with patch.object(service,'bounds_allowed',unjumpable):
            emitted,state=self.frontier(scene=s)
        self.assertEqual((lands(state,True),lands(state,False),self.candidates(state,key=key)),([],[],[]))

    def test_run_step_is_one_branch_of_one_or_two_run_ticks(self):
        s=step_up_scene()
        key='["step", "slab"]'
        steps=lambda state:sorted({local_counts(p)['R'] for p in state['pending'] if p['terminalSupport']=='slab' and not local_counts(p)['J']})
        early=lambda minimum:lambda p:dict(reason='early') if (p['terminalSupport']=='slab' and not local_counts(p)['J']
                                                               and local_counts(p)['R']<minimum) else None
        # The first-tick step (R 1) is taken; the step after one run tick (R 2) only when it fails; never later.
        for screen,runs in ((None,[1]),(early(2),[2]),(early(3),[])):
            with self.subTest(runs=runs):
                emitted,state=self.frontier(scene=s,screen=screen)
                self.assertEqual(steps(state),runs)
                self.assertEqual(self.candidates(state,key=key),[(key,*(runs or [None]),'kept' if runs else 'unreached')])
                self.assertEqual([r for r in self.reserves(state) if r[1]==key],[])

    def test_a_jump_now_ceiling_beats_its_run_up_which_waits_for_it_then_walks_to_n(self):
        # lid's underside is .5 above head height over start: a ceiling jump now, or after run ticks. low is
        # too deep for its run-off to beat N.
        s=ceiling_scene(-2.,lid=4.3)
        hits=lambda p:not p['profile']['grounded'][-1]
        emitted,state=self.frontier(scene=s)
        N=min(p['profile']['duration'] for p in emitted)
        lid='["ceiling", "lid"]'
        self.assertEqual(self.candidates(state,key=lid),[(lid,1,'dominated')])
        self.assertIn(('dominated',lid,1),self.reserves(state))
        self.assertFalse(any(local_counts(p)['R'] and not p['profile']['grounded'][-1] for p in state['pending']))
        A=next(r['A'] for r in state['minimumRunCandidates'] if r['key']==lid)
        # Once the jump-now ceiling hits die, the dominated run-up is built, then each next count below N.
        for _ in range(10):
            emitted,state=self.frontier(scene=s,continuation=self.without(state,hits))
        self.assertEqual(self.candidates(state,'kept',lid),[(lid,k,'kept') for k in range(1,N-A)])
        self.assertEqual([r for r in self.reserves(state) if r[1]==lid],[])

    def test_a_slab_boost_lands_like_a_two_tick_jump_and_sets_n(self):
        # The slab boost's choice stops at its jump tick; it lands on slab on the next input. goal is out of jump
        # reach, so that landing is N.
        s=step_up_scene(goal=3)
        emitted,state=self.frontier(scene=s)
        boost=next(p for p in state['pending'] if not p['profile']['grounded'][-1] and not local_counts(p)['R']
                   and any(e['case']=='slab_boost' for e in p['profile']['caseEvents']))
        self.assertEqual(self.landings(s,boost)['slab'],2)
        (widen,)=[h['programs'][0]['minimumRunSearch'] for h in state['alternatives'].values()
                  if h['programs'][0]['minimumRunSearch']['kind']=='widen']
        self.assertEqual(widen['lower'],2)
        self.assertIn(dict(ticks=2,owner='slab',node=boost['decisionNode']),widen['landings'])
        # No run-up jump fits under N = 2; only the walking step-up is built.
        self.assertEqual([(r['key'],r['outcome']) for r in state['minimumRunCandidates']],[('["step", "slab"]','kept')])

    def test_a_ceiling_jump_beats_with_its_built_landing_not_the_table(self):
        # The table puts a lid hit's landing on ledge, the highest top start reaches; with ledge screened out the
        # built hits land back on start, later, and the jump-now hit no longer beats its run-up.
        s=ceiling_scene(-2.,lid=4.3,ledge=2.4)
        lid='["ceiling", "lid"]'
        emitted,state=self.frontier(scene=s)
        (table,)=[r for r in state['minimumRunCandidates'] if r['key']==lid]
        self.assertEqual((table['k'],table['outcome']),(1,'dominated'))
        unledged=lambda p:dict(reason='ledge') if p['profile']['grounded'][-1] and p['terminalSupport']=='ledge' else None
        emitted,state=self.frontier(scene=s,screen=unledged)
        (kept,)=[r for r in state['minimumRunCandidates'] if r['key']==lid]
        (child,)=[p for p in state['pending'] if p.get('decisionNode')==kept['nodes'][0]]
        landed=min(self.landings(s,child,unledged).values())
        self.assertEqual((kept['k'],kept['outcome'],kept['total'],kept['A']),(1,'kept',landed,landed-1))
        self.assertGreater(kept['A'],table['A'])

    def test_without_n_a_scan_counts_a_ceiling_jump_by_its_landing(self):
        # Every landing off start without a ceiling hit, or without a run tick, is screened out: no jump-now
        # child lands elsewhere, and only a hit after a run tick reaches low.
        s=covered_scene(4.3)
        screen=lambda p:(dict(reason='late') if p['profile']['grounded'][-1] and p['terminalSupport']!='start'
                         and (not self.hits(p) or local_counts(p)['R']<1) else None)
        emitted,state=self.frontier(scene=s,screen=screen)
        (scan,)=[r for r in state['minimumRunCandidates'] if r['key']=='["scan", "block"]']
        (child,)=[p for p in state['pending'] if p.get('decisionNode')==scan['nodes'][0]]
        self.assertTrue(self.hits(child) and not child['profile']['grounded'][-1])
        self.assertEqual((scan['k'],scan['N']),(1,self.landings(s,child,screen)['low']))

    def test_a_runoff_competes_with_a_ceiling_jump_onto_its_block(self):
        # A jump-now lid hit lands on low before the unhit jump would; a run-off must land before it.
        s=covered_scene(4.3)
        key='["landing", "low"]'
        pending=self.frontier(scene=s)[1]['pending']
        bound=self.landings(s,next(p for p in pending if self.hits(p) and not local_counts(p)['R']))['low']
        unhit=min(p['profile']['duration'] for p in pending if p['terminalSupport']=='low' and local_counts(p)['J'])
        self.assertLess(bound,unhit)
        runoffs=lambda minimum:lambda p:(dict(reason='early') if p['profile']['grounded'][-1] and p['terminalSupport']=='low'
                                         and not local_counts(p)['J'] and local_counts(p)['R']<minimum else None)
        fits=[]
        for minimum in (3,4):
            with self.subTest(minimum=minimum):
                emitted,state=self.frontier(scene=s,screen=runoffs(minimum))
                (record,)=[r for r in state['minimumRunCandidates'] if r['key']==key]
                fits.append(minimum+record['A']<bound)
                self.assertEqual((record['N'],record['k'],record['outcome']),
                                 (bound,minimum if fits[-1] else None,'kept' if fits[-1] else 'unreached'))
        # One run count fits under the bound and the next does not.
        self.assertEqual(fits,[True,False])

    def test_when_n_block_dies_n_widens_to_the_next_landing(self):
        from parkour_solver.scene.normalize import prepare_scene
        # a is a quick landing, b a slow one; goal needs three run ticks (screen), so it only fits under b's N.
        s=prepare_scene(dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-5,-10,20,12,10],
            initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
            startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
            blocks=[dict(id='start', boxes=[[-2,0,-2,3,1,2]]), dict(id='goal', boxes=[[5,1,-1,6,2,1]]),
                    dict(id='a', boxes=[[0,0,2,1,1.5,3]]), dict(id='b', boxes=[[0,-2,-4,1,-1,-3]])],
            movementSearch=dict(types=['normal'], maxInputs=40)))
        # N comes from the jump-now landings only.
        landing=lambda state,name:min(p['profile']['duration'] for p in state['pending']
                                      if p.get('terminalSupport')==name and local_counts(p)['J'])
        emitted,state=self.frontier(scene=s,screen=self.late(3))
        goal='["anchor", "goal"]'
        self.assertEqual((emitted,self.candidates(state,key=goal)),([],[]))
        self.assertIn(('widen',None,None),self.reserves(state))
        na,nb=landing(state,'a'),landing(state,'b')
        emitted,state=self.frontier(scene=s,screen=self.late(3),continuation=self.without(state,lambda p:p.get('terminalSupport')=='a'))
        self.assertEqual(self.runs(emitted),[3])
        widened=[r for r in state['minimumRunCandidates'] if r['outcome']=='kept' and r['key']==goal]
        self.assertEqual([(r['key'],r['k'],r['lower'],r['N'],r['round']) for r in widened],[('["anchor", "goal"]',3,na,nb,1)])

    def test_deadline_inside_the_minimum_run_step_redoes_it_on_resume(self):
        from parkour_solver.movement.program import program_search_key
        keys=lambda programs:sorted(program_search_key(p) for p in programs)
        late=self.late(3)
        whole,expected=self.frontier(screen=late)
        def interrupted(p):
            if local_counts(p)['R']>=2:raise TimeoutError('deadline')
            return late(p)
        report={}
        emitted,state=self.frontier(screen=interrupted,report=report)
        self.assertEqual((report['termination'],emitted,self.runs(state['pending']),self.reserves(state)),
                         ('deadline',[],[0],[]))
        self.assertIsNotNone(state['expansion'])
        # The resumed call also expands one more queued program; arrivals stay alive so no reserve fires.
        rest,state=self.frontier(screen=late,continuation=json.loads(json.dumps(state)),keep_emitted=True)
        self.assertEqual(keys(p for p in rest if local_counts(p)['J']==1),keys(whole))
        self.assertEqual(self.reserves(state),self.reserves(expected))
        root=lambda log:[r for r in log if r['node'] is None]
        self.assertEqual(root(state['minimumRunCandidates']),root(expected['minimumRunCandidates']))


class AnchorNativeTests(unittest.TestCase):
    def test_cold_finite_landing_with_observable_internal_queries(self):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        s=flat_scene()
        fixture=dict(request=s,anchorSearch=dict(anchors=[]),settings=dict(seconds=5,score_seconds=2,
            max_solver_calls=20,score_call_limit=4,max_candidates=4))
        with PythonCompiler() as c:
            result,validation=run(fixture,c,python_executable=os.environ.get('PKC_IPOPT_PYTHON'))
        self.assertIsNotNone(result['best'])
        self.assertTrue(validation[0]['passed'])
        self.assertTrue(result['best']['candidate']['onGround'][-1])
        self.assertEqual(result['searchState']['dfs']['version'],8)
        self.assertTrue(result['anchorSearch']['hardLatches'])
        # Interim queries are relaxed; IPOPT runs only for alarm confirmations and frame-end re-solves (counted apart).
        self.assertEqual(result['work']['workerLaunches'],result['work']['confirmationIpoptCalls'])
        self.assertGreater(result['work']['conicCandidates'],0)
        self.assertGreaterEqual(result['work']['solverCalls'],result['work']['conicCandidates'])
        self.assertNotIn('model',result['best']['candidate'])
        self.assertTrue(result['anchorSearch']['nodes'])
        self.assertEqual(result['best']['route']['objective'],dict(axis='X',sense='MAX'))


@unittest.skipUnless(os.environ.get('PKC_IPOPT_PYTHON'), 'Set PKC_IPOPT_PYTHON for relaxed automatic search')
class RelaxedAutomaticSearchTests(unittest.TestCase):
    def search(self, **options):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.search.domain import InitialJumpDomain
        from parkour_solver.search.engine import find_checkpoint_route
        from tests.support.checkpoint_guidance import flat_scene
        scene = flat_scene()
        scene['movementSearch'].update(maxInputs=28, maxPrefixes=64)
        with PythonCompiler() as compiler:
            settings = dict(anchor_search={}, seconds=12, max_solver_calls=40,
                            program_filter=InitialJumpDomain([0], max_inputs=28),
                            python_executable=os.environ['PKC_IPOPT_PYTHON'])
            settings.update(options)
            result = find_checkpoint_route(scene, compiler, **settings)
            return scene, result, compiler

    def test_alarms_are_the_only_interim_ipopt_and_the_published_route_is_physical(self):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.validation.witness import replay_witness
        _, result, _ = self.search(post_alarm='ipopt')
        work = result['work']
        self.assertEqual(work['workerLaunches'], work['confirmationIpoptCalls'])
        self.assertGreater(work['conicCandidates'], 0)
        self.assertNotIn('model', result['best']['candidate'])
        with PythonCompiler() as compiler:
            self.assertTrue(replay_witness(prepare_scene(result['effectiveRequest']), result['best'], compiler)['passed'])

    def test_the_post_alarm_pipeline_answers_alarms_with_clarabel(self):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.validation.witness import replay_witness
        scene, result, _ = self.search()
        work = result['work']
        self.assertGreater(work['confirmations'], 0)
        self.assertGreater(work['confirmationClarabelSolves'], 0)
        self.assertEqual((work['confirmationIpoptCalls'], work['workerLaunches']), (0, 0))
        self.assertNotIn('model', result['best']['candidate'])
        with PythonCompiler() as compiler:
            self.assertTrue(replay_witness(prepare_scene(result['effectiveRequest']), result['best'], compiler)['passed'])
        # The answer to alarms is part of the run's identity: a run never resumes under the other one.
        with self.assertRaises(ValueError):
            self.search(resume_state=result['searchState'], post_alarm='ipopt')
        with self.assertRaises(ValueError):
            self.search(post_alarm='race')

    def test_a_work_only_run_does_not_read_the_clock_into_its_outcome(self):
        from tests.support.checkpoint_guidance import timeless
        _, reference, _ = self.search(work_only=True)
        clock = itertools.count(0., 1000.)  # every read is 1000 s later: any time limit would end the run
        with patch('time.monotonic', lambda: next(clock)):
            _, raced, _ = self.search(work_only=True)
            _, timed, _ = self.search()
        self.assertIn('deadline', timed['termination'])  # the clock binds a timed run at its first deadline
        self.assertIsNotNone(reference['best'])
        self.assertEqual(timeless(raced), timeless(reference))
        with self.assertRaises(ValueError):
            self.search(work_only=1)

    def test_a_work_only_replay_does_not_read_the_clock(self):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.validation.witness import replay_witness
        from parkour_solver.work import work_only
        _, result, _ = self.search(work_only=True)
        scene = prepare_scene(result['effectiveRequest'])
        clock = itertools.count(0., 1000.)
        with PythonCompiler() as compiler, patch('time.monotonic', lambda: next(clock)):
            with self.assertRaises(TimeoutError):  # the replay's own compile budget
                replay_witness(scene, result['best'], compiler)
            with work_only(True):
                self.assertTrue(replay_witness(scene, result['best'], compiler)['passed'])

    @patch.dict('os.environ', {'PKC_NATIVE_CORE': ''})  # records engine.solve_contact_branches, which a native leg solve never calls
    def test_search_runs_on_the_relaxation_and_publishes_frame_end_answers(self):
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.numerics import disk
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.validation.witness import replay_witness
        from parkour_solver.search import engine
        repairs = []
        def recorded(route, *args, **kwargs):
            solved = original(route, *args, **kwargs)
            repairs.append((route, kwargs['initial_variants'], kwargs['repair_scope']['solvePolicy'], solved['best']))
            return solved
        original = engine.solve_contact_branches
        # Without the alarm every witness stays relaxed until its frame-end re-solve.
        with patch.object(engine, 'solve_contact_branches', side_effect=recorded), \
             patch.object(disk, 'ALARM_FRACTION', 1.):
            _, result, _ = self.search()
        frame_ends = [(route, variants, policy) for route, variants, policy, _ in repairs if policy['numerical'] == 'full_strength']
        finishes = [best for _, _, policy, best in repairs
                    if policy['numerical'] != 'full_strength' and policy['purpose'] == 'terminal' and best is not None]
        # A frame-end re-solve repairs its relaxed witness's own branch route.
        self.assertEqual(len(frame_ends), result['work']['frameEnds'])
        self.assertTrue(all(variants is None and not policy['rankEqualCost'] for _, variants, policy in frame_ends))
        self.assertTrue(all(any(route == f['route'] for f in finishes) for route, _, policy in frame_ends
                            if policy['purpose'] == 'terminal'))
        relaxed = finishes[0]
        self.assertEqual(relaxed['candidate']['model'], 'relaxed_disk')
        self.assertNotIn('model', result['best']['candidate'])
        self.assertEqual(result['searchState']['dfs']['best']['candidate'], result['best']['candidate'])
        self.assertEqual(result['work']['workerLaunches'], 0)
        self.assertGreater(result['work']['conicCandidates'], 0)
        self.assertGreater(result['work']['frameEndIpoptCalls'], 0)
        with PythonCompiler() as compiler:
            scene = prepare_scene(result['effectiveRequest'])
            physical = replay_witness(scene, result['best'], compiler)
            self.assertTrue(physical['passed'])
            self.assertIsNone(physical['model'])
            checked = replay_witness(scene, relaxed, compiler)
            self.assertTrue(checked['passed'])
            self.assertEqual(checked['model'], 'relaxed_disk')
            perturbed = json.loads(json.dumps(relaxed))
            perturbed['candidate']['controls'][3][0] *= .9
            self.assertFalse(replay_witness(scene, perturbed, compiler)['passed'])

    def solve_relaxed(self, request):
        """Automatic search on the relaxed backend; returns its published, replayed physical route."""
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.search.engine import find_checkpoint_route
        from parkour_solver.validation.witness import replay_witness
        with PythonCompiler() as compiler:
            result = find_checkpoint_route(prepare_scene(request), compiler, anchor_search={}, seconds=20,
                                           max_solver_calls=40, python_executable=os.environ['PKC_IPOPT_PYTHON'])
            best = result['best']
            self.assertIsNotNone(best, result['termination'])
            work = result['work']
            self.assertGreater(work['conicCandidates'], 0)
            self.assertEqual(work['workerLaunches'], work['confirmationIpoptCalls'])
            self.assertGreater(work['frameEnds'], 0)
            self.assertNotIn('model', best['candidate'])
            self.assertTrue(replay_witness(prepare_scene(result['effectiveRequest']), best, compiler)['passed'])
            # The solve report reads a feasible node's alternatives from the repair it keeps beside its committed program.
            dfs = result['searchState']['dfs']
            nodes = [n for f in dfs['frames']+dfs['stack'] for n in f['generation'].get('continuation', {}).get('nodes', {}).values()]
            self.assertTrue(all(n['repairState']['completed'] for n in nodes if n['status'] == 'feasible'))
        return best

    def boxes(self, types, **blocks):
        return dict(version=1, sceneModel='collision_boxes', geometryBounds=[-10,-6,-10,20,12,10],
            initial=dict(position=[.5,1,.5], velocity=[.25,-.0784000015258789,0], yaw=-90),
            startBlock='start', goalBlock='goal', maxWallHits=0, maxContactCombinations=0,
            blocks=[dict(id=k, boxes=v) for k, v in blocks.items()],
            movementSearch=dict(types=types, maxInputs=30, maxPrefixes=96, maxQueuedPrefixes=128, maxChoicesPerType=16))

    def test_relaxed_route_slab_boosts_onto_a_step_and_jumps_on(self):
        best = self.solve_relaxed(self.boxes(['normal','stepping'], start=[[-2,0,-2,1,1,2]], slab=[[1,1,-2,4,1.5,2]],
                                             goal=[[6,0,-1,7,1.5,1]]))
        self.assertEqual(best['vertical']['contacts'][0]['case'], 'slab_boost')
        self.assertEqual(sum(best['plan']['jump']), 2)
        self.assertGreaterEqual(best['candidate']['positions'][-1][0], 5.7)

    def test_relaxed_routes_hit_a_ceiling_and_grind_under_one(self):
        from tests.support.stepping_cases import fixture
        best = self.solve_relaxed(self.boxes(['normal','ceiling'], start=[[-2,0,-2,3,1,2]], roof=[[1,3.5,-2,4,4.5,2]],
                                             goal=[[5,0,-1,6,1,1]]))
        self.assertIn(1, [c['direction'] for c in best['vertical']['contacts']])
        grind = dict(fixture('grind')['request'], movementSearch=dict(types=['normal','ceiling'], maxInputs=20))
        # The search needs the goal to be a face of its own, so the start floor ends where the goal begins and the goal
        # stands a sixteenth lower.
        boxes = dict(start=[[-4, 0, -3, .8, 1, 3]], goal=[[.8, 0, -1, 5, .9375, 2]])
        grind['blocks'] = [dict(b, boxes=boxes.get(b['id'], b['boxes'])) for b in grind['blocks']]
        self.assertEqual(self.solve_relaxed(grind)['vertical']['contacts'][0]['case'], 'grind')

    def test_relaxed_route_turns_toward_a_goal_off_the_initial_heading(self):
        best = self.solve_relaxed(self.boxes(['normal'], start=[[-2,0,-2,2,1,2]], goal=[[-1,0,4.5,1,1,6]]))
        self.assertGreater(max(best['candidate']['yaw'])-min(best['candidate']['yaw']), 30)
        self.assertGreater(best['candidate']['positions'][-1][1], 4.2)

    @patch.dict('os.environ', {'PKC_NATIVE_CORE': ''})  # records the Python generator's items; a native solve builds its own
    def test_relaxed_route_runs_off_the_start_and_jumps_from_the_lower_block(self):
        from parkour_solver.constraints.variants import ConstraintVariants
        built, original = [], ConstraintVariants.__init__
        def record(variants, *args, **options):
            original(variants, *args, **options)
            built.append((options.get('checks', ()), variants.items))
        with patch.object(ConstraintVariants, '__init__', record):
            best = self.solve_relaxed(self.boxes(['normal'], start=[[-2,0,-2,1,1,2]], middle=[[1,-1,-2,4,0,2]],
                                                 goal=[[6,-1,-1,7,0,1]]))
        plan = best['plan']
        self.assertFalse(any(plan['jump'][:plan['grounded'].index(False)]))
        self.assertEqual(sum(plan['jump']), 1)
        # The run-off's node solve leaves start by the face its screen carried, not by start's floor checks.
        walk = plan['grounded'].index(False)-1
        solves = [checks for checks, items in built if any(i.get('role') == 'walk_off' and i['offset'] == walk
                                                           and len(i['rows']) == 1 for i in items)]
        self.assertTrue(solves)
        self.assertFalse([c for checks in solves for c in checks if c['offset'] == walk and c['block']['id'] == 'start'])

    def test_a_cancelled_frame_end_solve_is_repeated_on_resume_and_nothing_else_is(self):
        import threading
        from parkour_solver import native_core
        from parkour_solver.bridge.python_compiler import PythonCompiler
        from parkour_solver.numerics import disk
        from parkour_solver.numerics.model import fingerprint, prepare
        fixture = dict(request=self.boxes(['normal'], start=[[-2,0,-2,1,1,2]], middle=[[1,-1,-2,4,0,2]], goal=[[6,-1,-1,7,0,1]]),
                       anchorSearch=dict(anchors=[]), settings=dict(seconds=20, score_seconds=4, max_solver_calls=40))
        requests, frame_ends, cancel_next = [], [], []
        solve, full_strength = disk.RelaxedDispatch.solve, disk.RelaxedDispatch.full_strength
        def key(problem, seconds):
            return fingerprint(prepare(dict(problem, seconds=seconds)))
        def frame_end_started(problem, seconds):
            frame_ends.append(key(problem, seconds))
            if cancel_next:
                cancel_next.pop().set()
        def recorded(dispatch, problem, **options):
            requests.append(key(problem, options['seconds']))
            return solve(dispatch, problem, **options)
        def frame_end(dispatch, problem, **options):
            frame_end_started(problem, options['seconds'])
            return full_strength(dispatch, problem, **options)
        # Native leg solves dispatch natively, past the Python seams.
        def observed(mode, problem, seconds, stop_on_feasible, result):
            if result is None and mode == 'solve':
                requests.append(key(problem, seconds))
            elif result is None and mode == 'full_strength':
                frame_end_started(problem, seconds)
        def session(compiler, saved, interrupt=False):
            cancel = threading.Event()
            if interrupt:
                cancel_next.append(cancel)
            return run(fixture, compiler, python_executable=os.environ['PKC_IPOPT_PYTHON'],
                       resume_state=json.loads(json.dumps(saved)) if saved else None, cancel_event=cancel)
        native = native_core.from_environment()
        if native is not None:
            native.set_request_observer(observed)
            self.addCleanup(native.set_request_observer, None)
        with PythonCompiler() as compiler, patch.object(disk.RelaxedDispatch, 'solve', recorded), \
                patch.object(disk.RelaxedDispatch, 'full_strength', frame_end):
            interrupted, _ = session(compiler, None, interrupt=True)
            rerun, validation = session(compiler, interrupted['searchState'])
            published = (len(requests), len(frame_ends))
            complete, _ = session(compiler, rerun['searchState'])
        self.assertEqual((interrupted['status'], interrupted['termination'], interrupted['best']), ('cancelled', 'cancelled', None))
        self.assertEqual(interrupted['work']['frameEnds'], 0)
        # The cancelled frame-end solve runs again exactly; no other request repeats.
        self.assertEqual(frame_ends[0], frame_ends[1])
        self.assertEqual(len(set(frame_ends)), len(frame_ends)-1)
        self.assertEqual(len(set(requests)), len(requests))
        self.assertTrue(validation[0]['passed'])
        self.assertNotIn('model', rerun['best']['candidate'])
        self.assertEqual((len(requests), len(frame_ends)), published)
        self.assertEqual(complete['best']['candidate'], rerun['best']['candidate'])


if __name__=='__main__':unittest.main()


class SideVariantFrontierTests(unittest.TestCase):
    """The frontier holds a move's other sides behind its forward side (sideVariant). Each fixture's root decision is
    one run tick from its start (a side's keep-outside row binds the take-off, which must not be the fixed start) with
    the start as its decision point; only its one-tick step or slab boost children are kept, so a forward's branch
    dies once it is expanded unless `live` keeps it."""
    def frontier(self, name, outcomes=(), *, case='slab_boost', live=False, evaluate=True, screen=None, drop=None,
                 continuation=None, alternative=False, max_prefixes=100):
        from parkour_solver.movement.generation import generate_choices
        from parkour_solver.movement.program import append_choice, boundary_state
        from parkour_solver.scene.normalize import prepare_scene
        from parkour_solver.search.identity import digest
        from parkour_solver.spatial.anchor_guides import leg_class
        from tests.support.paths import AUTONOMY_DATA
        raw = json.loads((AUTONOMY_DATA / 'fixtures/side-variants' / (name + '.json')).read_text())
        s, outcomes, log, forwards, alternatives, taken = prepare_scene(raw['request']), dict(outcomes), [], [], [], {}
        start = empty_program(s['initial'], threshold=0.)
        start['terminalSupport'] = s['startBlock']
        context = dict(mode='open', scene=s, program=start, state=boundary_state(start), interactionGate=None, threshold=0.,
                       maxInputs=40, maxEntryInputs=40)
        root = next(child for choice in generate_choices('normal', context) if choice['profile']['duration'] == 1
                    and not any(choice['profile']['jump']) for child in [append_choice(start, choice, max_inputs=40)]
                    if child is not None and child['terminalSupport'] == s['startBlock'])
        root['decisionPoint'] = s['initial']['position'][::2]
        def keep(p):
            cases = [e['case'] for e in p['profile'].get('caseEvents', [])]
            ok = p['profile']['duration'] == 1 and not cases or p['profile']['duration'] == 2 and cases == [case]
            if ok and drop and self.side(p) == drop:
                # Accepted when generated, dropped when taken from the queue.
                taken[drop] = taken.get(drop, 0) + 1
                return taken[drop] == 1
            return ok
        def evaluator(p, nodes, _):
            tag = p.get('sideVariant', {})
            log.append('alternative' if p.get('alternativeOf') else tag.get('side'))
            # The evaluated program comes back without its tag, as branch_program returns it.
            program = {k: v for k, v in p.items() if k != 'sideVariant'}
            if p.get('alternativeOf'):
                alternatives.append(program)
            status = outcomes.get(tag.get('side'), 'slack')
            if tag.get('forward'):
                # The tag carries the forward's own keep-outside row, shifted onto the child's take-off.
                self.assertIn(tag['row'], [r for r in p['profile']['positionConstraints'] if r['t1'] == 1])
                forwards.append(program)
            if status not in ('slack', 'tight'):
                return dict(status=status, program=program)
            held = [dict(program, decisionNode=digest([p['decisionNode'], 'alternative', 0]), alternativeOf=p['decisionNode'],
                         needsNodeSolve=True)] if alternative and tag.get('forward') else []
            return dict(status='feasible', program=program, alternatives=held,
                        **(dict(sideOutcome=status) if tag.get('forward') else {}))
        leg = raw['sideVariant']['leg']
        point = s['initial']['position'][::2]
        report = {}
        source = persistent_programs(s, settings=dict(movement_settings(s), maxPrefixes=max_prefixes), report=report,
            continuation=continuation, initial_programs=[root], threshold=0., program_filter=keep, screen=screen,
            node_evaluator=evaluator if evaluate else None, policy_context=dict(version=1, span=0),
            deadline=time.monotonic()+20,
            live_programs=lambda: alternatives if live == 'alternative' else forwards if live else [],
            context_adapter=lambda c: c.update(interactionGate=None,
                                               forward=dict(point=point, allowed=leg_class(leg)[1], margin=.3)))
        try:
            emitted = list(source)
        finally:
            source.close()
        return log, report['continuation'], emitted

    @staticmethod
    def side(p):
        """The side a step or slab boost enters by: its last keep-outside row (the tag is set only once queued)."""
        rows = [r for r in p['profile']['positionConstraints'] if r.get('name') == 'case:outside']
        return rows[-1]['mode'] + ('-' if rows[-1]['cmp'] == 'LE' else '+') if rows else None

    @staticmethod
    def held(state):
        return sorted(h['programs'][0]['sideVariant']['side'] for h in state['alternatives'].values()
                      if 'side' in h and not h['next'])

    def test_a_slack_forward_holds_its_sides_until_its_branch_dies(self):
        # corridor-long: the decision point faces the target's Z- side; X- and X+ only gain distance.
        log, state, _ = self.frontier('corridor-long', live=True)
        self.assertEqual((log, self.held(state)), (['Z-'], ['X+', 'X-']))
        record = {r['side']: r for r in state['sideVariants']}
        self.assertEqual(sorted(record), ['X+', 'X-'])
        (forward, side), = record['X-']['forwards']
        self.assertEqual((side, record['X-']['outcomes'], record['X-']['case'], record['X-']['face']),
                         ('Z-', {forward: 'slack'}, 'slab_boost', 'target'))
        # Once the forward's branch died, both are restored.
        log, state, _ = self.frontier('corridor-long')
        self.assertEqual((log[0], sorted(log[1:]), self.held(state)), ('Z-', ['X+', 'X-'], []))
        self.assertEqual(state['sideReserves'], [])

    def test_a_tight_failed_or_dropped_forward_promotes_its_sides(self):
        for outcome in ('tight', 'oracle_rejected', 'exhausted'):
            log, state, _ = self.frontier('corridor-long', {'Z-': outcome}, live=True)
            self.assertEqual((log[0], sorted(log[1:]), self.held(state)), ('Z-', ['X+', 'X-'], []), outcome)
            outcomes = {o for r in state['sideVariants'] for o in r['outcomes'].values()}
            self.assertEqual(outcomes, {'tight' if outcome == 'tight' else 'failed'}, outcome)
        # Dropped by the search policy when taken from the queue: never solved, it failed.
        log, state, _ = self.frontier('corridor-long', drop='Z-', live=True)
        self.assertEqual(sorted(log), ['X+', 'X-'])

    def test_a_held_side_waits_for_the_forward_node_alternatives(self):
        # The forward's held alternative sits beside it under the decision, not below it.
        log, state, _ = self.frontier('corridor-long', alternative=True, live='alternative')
        self.assertEqual((log, self.held(state)), (['Z-', 'alternative'], ['X+', 'X-']))
        log, state, _ = self.frontier('corridor-long', alternative=True)
        self.assertEqual((log[:2], sorted(log[2:])), (['Z-', 'alternative'], ['X+', 'X-']))

    def test_two_forwards_hold_their_side_while_either_is_slack(self):
        # two-forward-plus-side: the decision point is outside the target's X- and Z- sides.
        log, state, _ = self.frontier('two-forward-plus-side', {'Z-': 'tight'}, live=True)
        self.assertEqual((sorted(log), self.held(state)), (['X-', 'Z-'], ['X+']))
        log, state, _ = self.frontier('two-forward-plus-side', {'X-': 'tight', 'Z-': 'exhausted'}, live=True)
        self.assertEqual(sorted(log), ['X+', 'X-', 'Z-'])

    def test_a_held_side_survives_a_resume_and_never_restores_below_a_success(self):
        log, state, _ = self.frontier('corridor-long', live=True)
        saved = json.loads(json.dumps(state))
        again, _, _ = self.frontier('corridor-long', continuation=copy.deepcopy(saved))
        self.assertEqual(sorted(again), ['X+', 'X-'])
        forward, = {n for r in saved['sideVariants'] for n, _ in r['forwards']}
        saved['succeededNodes'].append(forward)
        again, state, _ = self.frontier('corridor-long', continuation=saved)
        self.assertEqual((again, self.held(state)), ([], ['X+', 'X-']))

    def test_a_side_held_mid_expansion_survives_a_resume(self):
        def interrupt(p):
            # The X sides of the slab boost are generated before its Z- forward: stop the expansion there once.
            if self.side(p) == 'Z-' and p['profile']['caseEvents'][-1]['case'] == 'slab_boost' and not stopped:
                stopped.append(True)
                raise TimeoutError('deadline')
        stopped = []
        log, state, _ = self.frontier('corridor-long', screen=interrupt, live=True)
        self.assertEqual(log, [])
        held = state['expansion']['sides']
        self.assertEqual(sorted(p['sideVariant']['side'] for move in held.values() for p in move['held']), ['X+', 'X-'])
        log, state, _ = self.frontier('corridor-long', screen=interrupt, live=True, continuation=json.loads(json.dumps(state)))
        self.assertEqual((log, self.held(state)), (['Z-'], ['X+', 'X-']))

    def test_sides_are_queued_at_once_without_a_forward_to_wait_for(self):
        def sides(programs):
            return sorted(self.side(p) for p in programs if self.side(p))
        # Without node solves nothing is held.
        _, state, _ = self.frontier('corridor-long', evaluate=False, max_prefixes=1)
        self.assertEqual((sides(state['pending']), state.get('sideReserves')), (['X+', 'X-', 'Z-'], None))
        # With them, the root's expansion reserves its sides behind the queued forward.
        _, state, _ = self.frontier('corridor-long', max_prefixes=1)
        (reserve,) = state['sideReserves']
        self.assertEqual((sides(state['pending']), sides(reserve['programs']), reserve['outcomes']), (['Z-'], ['X+', 'X-'], {}))
        # A screened forward leaves its sides queued.
        log, _, _ = self.frontier('corridor-long', live=True,
                                  screen=lambda p: dict(reason='off') if self.side(p) == 'Z-' else None)
        self.assertEqual(sorted(log), ['X+', 'X-'])
        # forward-goal: a normal step onto the goal is complete, has no node solve, and is emitted with its sides.
        log, state, emitted = self.frontier('forward-goal', case='normal_step', live=True)
        self.assertEqual((log, sides(emitted), state['sideReserves']), ([], ['X+', 'X-', 'Z-'], []))

    def test_a_held_side_keeps_a_run_tick_reserve_watching_it_waiting(self):
        from parkour_solver.search.frontier import restore_alternatives
        def program(node, parent):
            return dict(decisionNode=node, decisionParent=parent)
        def state(**fields):
            # Decision P kept a forward and its side after k run ticks and reserved run count k + 1 ('run'); the side
            # was then held behind the slack forward ('held').
            return dict(dict(pending=[], ready=[], expansion=None, succeededNodes=[], sideReserves=[],
                             decisionParents=dict(forward='P', side='P', run='P', child='forward'),
                             alternatives=dict(run=dict(programs=[program('run', 'P')], restored=[], next=0, watch=['forward', 'side']),
                                               held=dict(programs=[program('side', 'P')], restored=[], next=0, watch=['forward'],
                                                         side=['forward']))), **fields)
        self.assertFalse(restore_alternatives(state(pending=[program('child', 'forward')])))
        # The forward's branch died: the side is restored and the reserve waits for it, then for its branch.
        s = state()
        self.assertTrue(restore_alternatives(s))
        self.assertEqual([p['decisionNode'] for p in s['pending']], ['side'])
        self.assertFalse(restore_alternatives(s))
        s['pending'] = []
        self.assertTrue(restore_alternatives(s))
        self.assertEqual([p['decisionNode'] for p in s['pending']], ['run'])
        # A side still waiting for its forward's outcome is held too.
        s = state(sideReserves=[dict(programs=[program('side', 'P')], forwards=[['forward', 'Z-']], outcomes={})])
        del s['alternatives']['held']
        self.assertFalse(restore_alternatives(s))
