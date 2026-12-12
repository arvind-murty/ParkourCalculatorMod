"""Trace a finished solve per partial route and render it as a Markdown report."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import subprocess

from tools.paths import STANDALONE_ROOT

# The solver's values, for the labels: native/cpp/src/constraints/encounters.cpp kPhases,
# include/pkc/heuristics/held_ticks.hpp kNaturalFitFactor, src/search/repair.cpp kKept - 1 and kQueuedGap.
PHASES = ('Y', 'X', 'Z')
NATURAL_FIT_FACTOR = .7
QUEUED_LIMIT = 2
QUEUED_GAP = 0.3
REPORT_TOOL = STANDALONE_ROOT / 'build/native/cpp/pkc_report'


MODES, COMPARISONS = ('DXZ', 'DZX', 'F', 'X', 'Y', 'Z'), ('EQ', 'GE', 'LE')  # the solver's enum order


def branch_key(rows):
    """The key the solver files a repair branch's choices under (search/repair.cpp branch_key): the digest of its
    distinct (t1, mode, cmp, rhs) in the solver's order."""
    rows = sorted({(r['t1'], MODES.index(r['mode']), COMPARISONS.index(r['cmp']), r['rhs']) for r in rows})
    text = json.dumps([[t1, MODES[mode], COMPARISONS[cmp], rhs] for t1, mode, cmp, rhs in rows], sort_keys=True)
    return hashlib.sha256(text.encode()).hexdigest()


def read_report(path, tool=REPORT_TOOL):
    """A saved solve report as JSON, read by pkc_report."""
    return json.loads(subprocess.run([str(tool), str(path)], check=True, capture_output=True, text=True).stdout)


def save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, allow_nan=False, indent=2))


def frames(state):
    seen = set()
    for group in ('stack','suspended','goalQueue','frames'):
        for frame in state['dfs'].get(group,[]):
            if frame['id'] not in seen:
                seen.add(frame['id'])
                yield frame


def face_text(name):
    """A face name for reading: its blocks in capitals, then its side as named (`B5+B6 X+`, `B3 under`; a top face is
    named by its blocks alone)."""
    blocks, _, rest = name.partition(' ')
    return blocks.upper()+(' '+rest if rest else '')


def route(frame, record):
    return dict(frame=frame['id'],goal=frame['goal']['face'],record=record['id'],
                recordStatus=record['status'],node=(record.get('nodeFeasibility') or {}).get('status'))


def request_owners(state):
    owners = {}
    for frame in frames(state):
        for record in frame['records']:
            # Blocked attempts (passage timing, vertical schedule) build no numerical problem and carry no hash.
            for attempt in record['program'].get('repairState',{}).get('attemptLog',[]):
                if 'problemHash' not in attempt:
                    continue
                rows = owners.setdefault(attempt['problemHash'],[])
                owner = route(frame,record)
                if owner not in rows:
                    rows.append(owner)
    return owners


def stop_report(state, requests):
    suspended = []
    for frame in state['dfs'].get('suspended',[]):
        repairs = [r['program'].get('repairState',{}) for r in frame['records']]
        suspended.append(dict(frame=frame['id'],goal=frame['goal']['face'],records=len(frame['records']),
            unresolvedBranches=sum(len(r.get('unresolved') or []) for r in repairs),
            pendingBranches=sum(len(r.get('pending') or []) for r in repairs)))
    rejected = [route(frame,record) for frame in frames(state) for record in frame['records']
                if (record.get('nodeFeasibility') or {}).get('status') == 'oracle_rejected']
    unknown = [dict(index=r['index'],fingerprint=r['fingerprint'],status=r['status'],workerStatus=r.get('workerStatus'),
                    backend=r.get('backend'),owners=r.get('owners',[]))
               for r in requests if r.get('status') == 'unknown']
    return dict(suspendedFrames=suspended,oracleRejectedRoutes=rejected,unknownRequests=unknown)


def encounter_trace(entry):
    def face(i):
        return side(entry['sides'][i])
    def phase(at):
        return [at//3,PHASES[at%3]]
    return dict(owner=entry['owner'],faces=entry['faces'],segment=entry['segment'],
                possiblePhases=entry['possiblePhases'],
                coveredPhases=[dict(phase=phase(at),certainFaces=[face(i) for i in certain])
                               for at,certain in entry['coveredPhases']],
                excludedFaces=[dict(phase=phase(at),face=face(i)) for at,i in entry['excludedFaces']],
                verticalClear=[dict(phase=phase(at),face=face(i)) for at,i in entry['verticalClear']],
                uncertain=[phase(at) for at in entry['uncertain']])


def item_label(item):
    if 'faces' in item:
        return item.get('owner'), [item['begin'],item['end']]
    if 'contactCheck' in item:
        return 'contact check', [item['contactCheck']['offset']]*2
    rows = [r for option in item.get('rows',[]) for r in option]
    ticks = [r['t1'] for r in rows]
    name = dict(contact_region=' region',walk_off=' walk-off').get(item.get('role'))
    return (item['face']+name if name else 'route guard'), [min(ticks),max(ticks)] if ticks else None


def family_sides(choices, rows_by_key, family, regions=()):
    """A family's sides: its first point's obstacle choices and the contact rectangles its rows pick. `rows_by_key` maps
    a branch key to the branch's rows (its completed branches)."""
    first = family['points'][0]['keys'][0]
    chosen = {(r['t1'],r['mode'],r['cmp'],r['rhs']) for r in rows_by_key.get(first,[])}
    rectangles = [f'{face_text(item["face"])}: '+region_text(option) for item in regions for option in item['rows']
                  if all((r['t1'],r['mode'],r['cmp'],r['rhs']) in chosen for r in option)]
    return '; '.join([f'{face_text(p["owner"])}: '+' then '.join(side(f) for f in p['faces'])
                      for p in choices.get(first,[])]+rectangles) or 'no obstacle sides'


def family_point(point, index):
    ticks = plural(len(point['switches']),'input').split()[1]+' '+', '.join(map(str,point['switches'])) if point['switches'] else 'no switch'
    solved = ', '.join(f'#{index[k]}' for k in point['keys'] if k in index)
    outcome = (number(point['objective']) if point['rank'] is not None else
               'infeasible' if point['status'] == 'settled' else 'not solved')
    return f'{ticks} ({solved+": " if solved else ""}{outcome})'


def repair_trace(repair):
    generation = repair.get('constraintGeneration') or {}
    attempts = {a['problemHash']:dict(status=a['status'],reason=(a.get('certificate') or {}).get('reason'))
                for a in repair.get('attemptLog',[]) if 'problemHash' in a}
    items = generation.get('items',[])
    return dict(
        encounters=[dict(owner=i['owner'],faces=i['faces'],begin=i['begin'],end=i['end'])
                    for i in items if 'faces' in i],
        contactChecks=sum('contactCheck' in i for i in items),
        contactRegions=[dict(ticks=sorted({r['t1'] for option in i['rows'] for r in option}),face=i['face'],
                             options=i['rows']) for i in items if i.get('role') == 'contact_region'],
        generatorMetrics=generation.get('metrics',{}),
        preparedEncounters=[encounter_trace(e) for e in generation.get('encounterLog',[])],
        faceOwners=sorted({(e['owner'],e['owner'],b['axis'],'GE' if b['direction'] > 0 else 'LE',b['plane'])
                           for e in generation.get('encounterLog',[]) if e['possiblePhases']
                           for s in e['sides'] for b in s['bounds']}),
        droppedOptions=[dict(d,owner=next((i['owner'] for i in items if i.get('faces') == d['faces']),None))
                        for d in generation.get('droppedOptions',[])],
        screenRejections=[dict(rowsHash=e['rowsHash'],**e['proof'],
                               **(dict(zip(('encounter','segment'),item_label(items[e['item']])),
                                       optionRows=e['optionRows'],passage=e.get('passage'))
                                  if 'item' in e else {}))
                          for e in generation.get('screenExclusions',[])],
        alternatives=[dict(branch=c['branch'],rows=c['rows'],status=c['status'],validation=c.get('validationStatus'),
                           oracleRejected=c.get('oracleRejected',False),proven=c.get('proven',False),
                           certificates=[e['reason'] for e in c.get('certificates',[])],
                           solves=[dict(problemHash=h,**attempts.get(h,{})) for h in c.get('problemHashes',[])])
                      for c in repair.get('completed',[])],
        families=[dict(sides=family_sides(repair.get('interactionChoices',{}),
                                          {c['branch']:c['rows'] for c in repair.get('completed',[])},f,
                                          [i for i in items if i.get('role') == 'contact_region']),
                       points=[dict({k:p[k] for k in ('switches','status','rank','objective','keys')},
                                    held=len(p['held'])) for p in f['points']])
                  for f in (repair.get('families') or {}).values()],
        kept=branch_key(repair['incumbent']['rows'])
             if repair.get('incumbent') else None,
        unresolved=[b['rows'] for b in repair.get('unresolved') or []],
        pending=[b['rows'] for b in repair.get('pending') or []])


def block_names(scene):
    """Collision solid -> its block id; a scene block is one box."""
    solids = ((scene or {}).get('collisionScene') or {}).get('solids', [])
    return {tuple(solids[block['solidIndex']]):block['id'] for block in (scene or {}).get('blocks', [])
            if 'solidIndex' in block}


# Rows putting the player beside a case's block before the case, as (row name, ticks after the case input, axes): the
# side it enters from (a blip keeps clear of it on its landing tick), or a corner's X side then its Z side.
SIDE_ROWS = dict(grind=[('grind:outside',0,'XZ')], normal_step=[('case:outside',0,'XZ')], slab_boost=[('case:outside',0,'XZ')],
                 blip=[('blip:wall_avoid',0,'XZ')], blip_up=[('blip_up:outside',0,'XZ')],
                 corner_jump_cancel=[('case:outside',0,'X'),('case:outside',1,'Z')],
                 corner_blip=[('case:outside',0,'X'),('case:outside',1,'Z')],
                 corner_blip_up=[('case:outside',0,'X'),('case:outside',1,'Z')])


def movement(profile, names):
    def where(event):
        # An event names its face; ladder events name a block or carry boxes.
        boxes = event['boxes'] if 'boxes' in event else [event['box']] if 'box' in event else []
        members = sorted({names.get(tuple(box),'unnamed box') for box in boxes}) or ['unnamed box']
        return dict(face=event.get('face') or event.get('blockId') or '+'.join(members),
                    tick=event.get('offset'))
    events = profile.get('contactEvents',[])
    def case(event):
        tick = event.get('input',event.get('offset'))
        entries = [r['mode']+('+' if r['cmp'] == 'GE' else '-') for name,after,axes in SIDE_ROWS.get(event.get('case'),[])
                   for r in profile.get('positionConstraints',[])
                   if r.get('name') == name and r.get('t1') == tick+after and r['mode'] in axes]
        lower = event.get('lowerFace')
        # A step's take-off keeps out from under each low ceiling (`ceiling_clear:<owner>` rows).
        ceilings = [(r['name'].split(':',1)[1],r['mode']+('+' if r['cmp'] == 'GE' else '-'))
                    for r in profile.get('positionConstraints',[])
                    if r.get('name','').startswith('ceiling_clear:') and r.get('t1') == tick]
        return dict(case=event.get('case'),tick=tick,entries=entries,ceilings=ceilings,
                    **({'face':event['face']} if 'face' in event else {}),
                    **({'lower':lower} if lower else {}))
    return dict(jumps=[t for t,jump in enumerate(profile.get('jump',[])) if jump],
                landings=[where(e) for e in events if e.get('role') == 'landing'],
                ceilings=[where(e) for e in events if e.get('role') == 'ceiling'],
                # A hit moving +X meets the box's X- side; a named face is already that side.
                walls=[dict(where(e),side=None if 'face' in e else e['axis']+('-' if e['direction'] > 0 else '+'))
                       for e in events if e.get('role') == 'contact'],
                cases=[case(e) for e in profile.get('caseEvents',[])])


def side(face):
    if face['axis'] == 'Y':
        return 'over' if face['direction'] > 0 else 'under'
    return ''.join(b['axis']+('+' if b['direction'] > 0 else '-') for b in face.get('bounds') or [face])


def route_trace(state, scene=None):
    names = block_names(scene)
    records = {record['id']:record for frame in frames(state) for record in frame['records']}
    routes = []
    for frame in sorted(frames(state),key=lambda f:f['id']):
        owners, accepted = {}, {}
        for record in frame['records']:
            repair = record['program'].get('repairState',{})
            if repair.get('completed') and record['candidateKey'] not in owners:
                owners[record['candidateKey']] = record
                for c in repair['completed']:
                    for h in c.get('problemHashes',[]):
                        accepted[h] = c['rows']
        parent = records.get((frame.get('parent') or {}).get('candidate'))
        walls = (parent.get('witness') or {}).get('plan',{}).get('walls',[]) if parent else []
        retained = [{k:v for k,v in w.items() if k in ('mode','t1','t2','op','cmp','rhs','name')} for w in walls
                    if w['mode'] != 'F' and not w.get('name','').startswith('checkpoint_probe:')]
        for record in frame['records']:
            rows = record['program']['profile']['positionConstraints']
            witness = record.get('witness')
            owner = owners.get(record['candidateKey'])
            routes.append(dict(route(frame,record),parent=parent['id'] if parent else None,
                ticks=record.get('ticks'),repairOwner=owner['id'] if owner else None,
                solvedTicks=witness['plan']['ticks'] if witness else None,
                objective=witness['candidate'].get('objective') if witness else None,
                acceptedAlternative=accepted.get(witness['problemHash']) if witness else None,
                deferred=deferred_text((witness or {}).get('geometryCheck')),
                inheritedRows=[r for r in retained if r in rows],
                movement=movement(record['program']['profile'],names),
                seededFacings='guideSeedYaw' in record['program'],
                repair=repair_trace(record['program']['repairState']) if record is owner else None))
    return routes


def deferred_text(check):
    """A clip the route's solve left to the next movement (its switch window reaches past the program's end)."""
    if not check or not check.get('deferred'):
        return None
    return (f'Deferred to the next movement: {face_text(check["face"])} at tick {check["tick"]} phase '
            f'{"XYZ"[check["axis"]]} (its switch window runs past the program\'s end, after '
            f'{face_text(check["deferred"])})')


def steps(profile, start, names, sides=()):
    """A node's own movement from input `start` in tick order: run ticks, jumps, walk-offs, obstacle faces, contacts
    and landings. A landing input ends an airtime (a node can start on one, after a two-tick jump); the ground inputs
    after it are run ticks. `sides` are kept obstacle choices, each face a list of (blocks, side) bounds."""
    m = movement(profile, names)
    end, jumps = len(profile.get('jump',[])), set(m['jumps'])
    ground = {l['tick']:l['face'] for l in m['landings'] if l['tick'] is not None and l['tick'] not in jumps}
    out = [(t,f'jumps t{t}') for t in jumps if t >= start]
    t = start
    while t < end:
        if t not in ground:
            t += 1
            continue
        face, first = ground[t], t
        while t+1 in ground and ground[t+1] == face:
            t += 1
        if first > 0 and first-1 not in ground:
            out.append((first,f'lands on {face_text(face)} t{first}'))
            first += 1
        if t >= first:
            out.append((first,f'runs {plural(t-first+1,"tick")} on {face_text(face)} ({ticks_text(list(range(first,t+1)))})'))
        if t+1 < end and t+1 not in jumps:
            out.append((t+1,f'walks off {face_text(face)} after t{t}'))
        t += 1
    out += [(c['tick'],f'hits the ceiling {face_text(c["face"])} t{c["tick"]}') for c in m['ceilings'] if c['tick'] >= start]
    out += [(w['tick'],wall_text(w)) for w in m['walls'] if w['tick'] >= start]
    out += [(c['tick'],case_text(c)) for c in m['cases'] if c['tick'] is not None and c['tick'] >= start]
    out += [(p['segment'][0],'keeps to '+', then '.join(' and '.join(f'the {face} side of {blocks}' for blocks,face in bounds)
                                                     for bounds in p['faces'])+
             f' (t{p["segment"][0]}-{p["segment"][1]})') for p in sides if p['segment'][1] >= start]
    return ', '.join(text for _,text in sorted(out,key=lambda o:o[0])) or 'no movement of its own'


def wall_text(w):
    # A ladder contact names a block, so its side comes from the hit's direction.
    return f'hits {face_text(w["face"])}'+(f'\'s {w["side"]} face' if w['side'] else '')+f' t{w["tick"]}'


def case_text(c):
    """A named case with its faces: the lower face a blip lands on, the side entered from or kept clear of, and the
    corner a corner case passes (it ends beside the face, not on it)."""
    # The verb names the side, so the face shows its blocks: a grind's face is an underside ("b3 under").
    block, side = face_text(c.get('face','?').split(' ')[0]), '/'.join(c['entries'])
    landing = f'lands on {face_text(c["lower"])} and ' if c.get('lower') else ''
    ceilings = ''.join(f', keeping to the {s} side of ceiling {face_text(owner)}' for owner,s in c.get('ceilings',[]))
    if c['case'] in ('corner_jump_cancel','corner_blip','corner_blip_up'):
        verb = dict(corner_jump_cancel='corner jump cancel',corner_blip='corner blips',corner_blip_up='corner blips up')[c['case']]
        return f'{landing}{verb} past {block}\'s {"".join(c["entries"]) or "?"} corner t{c["tick"]}{ceilings}'
    verb = dict(grind='grinds under', blip='blips onto', blip_up='blips up onto').get(c['case'],c['case'].replace('_',' ')+' onto')
    return f'{landing}{verb} {block} t{c["tick"]}'+(f' from its {side} side' if side else '')+ceilings


def node_trace(state, scene=None):
    """Per frame, the decision nodes it solved (in solve order) and what each node's expansion generated."""
    names = block_names(scene)
    trees = {}
    for frame in frames(state):
        source = frame['generation'].get('continuation') or {}
        if not source.get('nodes'):
            continue
        roots = [p.get('decisionNode') for p in frame.get('parents',[])]
        parents = source.get('decisionParents',{})
        def solved(key):
            # A held reserve or alternative is its own decision key; its owner is the nearest solved node above it.
            while key is not None and key not in source['nodes'] and key not in roots:
                key = parents.get(key)
            return key
        pruned, runs, queued = {}, {}, Counter()
        for exclusion in source.get('exclusions',[]):
            reasons = pruned.setdefault(solved(exclusion.get('node')),Counter())
            reasons[exclusion['proof'].get('reason')] += 1
        for candidate in source.get('takeoffCandidates',[]):
            runs.setdefault(solved(candidate['node']),[]).append(candidate)
        held_sides = {}
        for record in source.get('sideVariants',[]):
            restored = bool(source.get('alternatives',{}).get(record.get('alternative'),{}).get('restored'))
            held_sides.setdefault(solved(record['node']),[]).append(dict(record,restored=restored))
        held_backward = {}
        for alternative in source.get('alternatives',{}).values():
            if alternative.get('backward'):
                program = alternative['programs'][0]
                held_backward.setdefault(solved(alternative['watch'][0]),[]).append(dict(
                    held_move(program),verdict=program['heldBackward'],restored=alternative.get('next',0) > 0))
        built = {}
        for arrival, moves in source.get('ledger',{}).items():
            built.setdefault(solved(None if arrival == 'frameStart' else arrival),[]).extend(moves)
        for program in source.get('pending',[]):
            queued[solved(program.get('decisionParent') if program.get('needsNodeSolve') else program.get('decisionNode'))] += 1
        ends = {key:node['program']['movementUnits'][-1]['end'] for key,node in source['nodes'].items()}
        nodes = []
        for key, node in source['nodes'].items():
            program = node['program']
            repair = node.get('repairState') or program.get('repairState')
            kept = (repair or {}).get('incumbent')
            # Every side of a passage avoids its one hit face, the passage owner.
            sides = [dict(segment=p['segment'],faces=[[(face_text(p['owner']),side(b)) for b in f.get('bounds') or [f]]
                                                      for f in p['faces']])
                     for p in (repair.get('interactionChoices',{}).get(branch_key(kept['rows']),[])
                               if kept else [])]
            parent = solved(node['parent'])
            start = ends.get(parent,(frame.get('goalRequest') or {}).get('afterTick',0))
            nodes.append(dict(node=key,parent=parent,status=node['status'],depth=node['depth'],start=start,
                              end=ends[key],steps=steps(program['profile'],start,names,sides),
                              repair=repair_trace(repair) if repair else None,
                              pruned=dict(pruned.get(key,{})),takeoffs=runs.get(key,[]),queued=queued[key],
                              sideVariants=held_sides.get(key,[]),heldBackward=held_backward.get(key,[]),
                              built=built.get(key,[])))
        generation = frame['generation']
        trees[frame['id']] = dict(goal=frame['goal']['face'],nodes=nodes,
            rootPruned=dict(sum((pruned.get(r,Counter()) for r in roots),Counter())),
            rootTakeoffs=[c for r in roots for c in runs.get(r,[])],rootQueued=sum(queued[r] for r in roots),
            rootSideVariants=[s for r in roots for s in held_sides.get(r,[])],
            rootHeldBackward=[h for r in roots for h in held_backward.get(r,[])],
            rootBuilt=[m for r in dict.fromkeys([None,*roots]) for m in built.get(r,[])],
            generated=generation.get('generated'),screened=generation.get('screenedPrefixes'),
            policyRejections=generation.get('policyRejections'),expanded=generation.get('totalExpandedPrefixes'),
            generatedPolicyRejections=sum(r.get('search_policy',0) for r in pruned.values()),
            unexpanded=len(source.get('pending',[])))
    return trees


TERMINATIONS = dict(
    deadline='used its whole time budget',
    exhausted='explored every runnable alternative',
    numerical_unknown='ran out of runnable work; the only work left is retrying solves that came back unknown',
    cancelled='was cancelled')
CHECKS = dict(
    interval_reach_contradiction='interval reachability',
    norm_reach_contradiction='travel-distance reachability',
    disk_control_relaxation_infeasible='disk control relaxation',
    passage_timing='passage timing',
    vertical_schedule='vertical schedule',
    interaction_row_unreachable='single-row reachability',
    interaction_region_unreachable='region reachability',
    interaction_distance_unreachable='distance reachability',
    required_interaction_unreachable='required contact reachability',
    contact_reach_contradiction='contact reachability',
    launch_support_not_left='leaving the launch support',
    search_policy='search policy (time, hard-anchor latch or minimum-run bound)',
    optimistic_remaining_time_exceeds_incumbent='time bound (cannot finish before the best route)',
    elapsed_inputs_exceed_incumbent_finish='time bound (already past the best route\'s finish)',
    global_single_jump_latch='hard-anchor latch',
    higher_ticks_without_structural_advantage='slower than a peer at the anchor (no structural advantage)',
    entry_against_guide='entered by a move the decision\'s guide leg disallows',
    side_behind='entered across the side opposite a side the decision point faces',
    closer='ending farther from the target than the decision point',
    arrives_away='ending past the target')
OUTCOMES = dict(
    feasible='feasible',
    exhausted='no alternative survived (backtracks)',
    oracle_rejected='every alternative infeasible (IPOPT local or a pre-solve proof)',
    suspended='interrupted before its alternatives were decided',
    untested='not solved')


def generator_exclusions(result):
    """The movement generators' reachability rejections per DFS frame, one row per choice and check."""
    grouped = {}
    for entry in (result.get('interactionGate') or {}).get('exclusions', []):
        owner, role, ticks = face_text(entry['owner']), entry['role'], [entry['input']]
        proof = example = innermost(entry['proof'])
        area = 'X [{:.3f}, {:.3f}] × Z [{:.3f}, {:.3f}]'.format(*(entry['horizontal'][i] for i in (0, 2, 1, 3)))
        row = grouped.setdefault((entry.get('frame'), owner, role, area, proof.get('reason')),
                                 dict(owner=owner, role=role, area=area, check=proof.get('reason'), ticks=set(), count=0,
                                      example=example))
        row['ticks'].update(t for t in ticks if t is not None)
        row['count'] += 1
    frames = {}
    for (frame, *_), row in grouped.items():
        frames.setdefault(frame, []).append(dict(row, ticks=sorted(row['ticks'])))
    return frames


def innermost(proof):
    """The first concrete reason inside a nested reachability proof."""
    while True:
        if isinstance(proof.get('proof'), dict):
            proof = proof['proof']
        elif proof.get('phases'):
            proof = proof['phases'][0]
        elif proof.get('alternatives'):
            proof = proof['alternatives'][0]
        else:
            return proof


def exclusion_lines(rows):
    if not rows:
        return []
    return ([f'Choices the movement generators ruled out by reachability before building them: {sum(r["count"] for r in rows)} '
             '(a choice is checked again for every prefix the frame extends, for a jump and a no-jump start, and by every '
             'generator that offers it, so one choice can be ruled out several times).','']+
            table(['Choice','Player-centre area','Ticks','Check','Times','Example'],
                  [[f'{r["owner"]} {r["role"]}',r['area'],ticks_text(r['ticks']),CHECKS.get(r['check'],r['check']),
                    r['count'],proof_text(r['example'])]
                   for r in sorted(rows, key=lambda r: (r['owner'], r['role'], r['area'], r['ticks']))]))


def ticks_text(ticks):
    runs, start = [], None
    for i, t in enumerate(ticks):
        start = t if start is None else start
        if i+1 == len(ticks) or ticks[i+1] != t+1:
            runs.append(f't{start}' if start == t else f't{start}-{t}')
            start = None
    return ', '.join(runs) or '-'


def solver(request):
    return 'Clarabel' if request.get('backend') == 'clarabel' else 'IPOPT'


def counted_as(request):
    if request.get('backend') == 'clarabel' and request.get('status') == 'unknown':
        return 'infeasible (disk relaxation)'
    return 'infeasible (IPOPT local)' if request.get('workerStatus') == 'Infeasible_Problem_Detected' else None


def solve_text(solve, request_index):
    request = request_index.get(solve['problemHash'], {})
    if solve.get('status') == 'blocked':
        verdict = f'infeasible ({CHECKS.get(solve.get("reason"), solve.get("reason"))})'
    else:
        verdict = counted_as(request) or solve.get('status', '?')
    return ((f'request {request["index"]} ' if request else '')+verdict+
            (f', {solver(request)} {request["workerStatus"]}' if request.get('workerStatus') else '')+
            (f', {request["seconds"]:.2f} s' if request.get('seconds') is not None else ''))


def alternative_outcome(alternative, request_index):
    """An alternative without a solution is infeasible when every attempt was proved infeasible or IPOPT
    reported local infeasibility for all of them; the search then does not retry it."""
    if alternative['proven']:
        return 'infeasible ('+', '.join(sorted({CHECKS.get(r, r) for r in alternative['certificates']}))+')'
    if alternative['oracleRejected']:
        rows = [request_index[s['problemHash']] for s in alternative['solves']
                if request_index.get(s['problemHash'], {}).get('workerStatus')]
        if rows and all(r.get('backend') == 'clarabel' for r in rows):
            return 'infeasible (disk relaxation)'
        statuses = sorted({r['workerStatus'] for r in rows})
        return 'infeasible (IPOPT local)' if statuses == ['Infeasible_Problem_Detected'] else 'rejected (IPOPT '+', '.join(statuses)+')'
    return alternative['status']


def plural(count, noun):
    return f'{count} {noun}' if count == 1 else f'{count} {noun}s'


def number(value):
    return f'{value:.3f}' if isinstance(value,(int,float)) else str(value)


def rows_text(rows, owners=(), digits=3):
    parts = {}
    for row in rows:
        if isinstance(row,(list,tuple)):
            tick, axis, cmp, rhs = row
        else:
            tick, axis, cmp, rhs = row['t1'], row['mode'], row['cmp'], row['rhs']
        parts.setdefault((axis,cmp,rhs),[]).append(tick)
    text = []
    for (axis,cmp,rhs),ticks in sorted(parts.items(),key=lambda kv:min(kv[1])):
        names = sorted({o for o,a,c,plane in owners if a == axis and c == cmp and abs(plane-rhs) < 1e-4})
        ticks = sorted(set(ticks))
        spans, start = [], ticks[0]
        for previous, tick in zip(ticks,ticks[1:]+[None]):
            if tick != previous+1:
                spans.append(f't{start}' if start == previous else f't{start}-{previous}')
                start = tick
        text.append(('/'.join(names)+': ' if names else '')+
                    f'{axis} {"≥" if cmp == "GE" else "≤" if cmp == "LE" else "="} {rhs:.{digits}f} at {", ".join(spans)}')
    return '; '.join(text) or 'none'


def region_text(rows):
    bounds = {}
    for row in rows:
        bounds.setdefault(row['mode'],{})[row['cmp']] = row['rhs']
    if not bounds or not set(bounds) <= {'X','Z'} or any(set(v) != {'GE','LE'} for v in bounds.values()):
        return rows_text(rows) if rows else ''
    return ' × '.join(f'{axis} [{bounds[axis]["GE"]:.3f}, {bounds[axis]["LE"]:.3f}]' for axis in sorted(bounds))


def phases_text(phases):
    keys = sorted(3*tick+PHASES.index(sweep) for tick,sweep in phases)
    label = lambda at:f'{at//3}{PHASES[at%3]}'
    spans, start = [], keys[0] if keys else None
    for previous, at in zip(keys,keys[1:]+[None]):
        if at != previous+1:
            spans.append(label(start) if start == previous else f'{label(start)}-{label(previous)}')
            start = at
    return ', '.join(spans)


def proof_text(entry):
    reason = entry.get('reason')
    if reason == 'norm_reach_contradiction':
        return (f'state {entry["state"]} unreachable from state {entry["previousState"]} '
                f'(gap {number(entry["gap"])} > travel {number(entry["travelUpperBound"])})')
    if reason == 'interval_reach_contradiction':
        return f'empty {"XZ"[entry["axis"]]} interval at state {entry["state"]}'
    if reason == 'interaction_row_unreachable':
        required = entry['required']
        return (f'{entry["axis"]} at tick {entry["tick"]} must be {"≥" if required["cmp"] == "GE" else "≤"} '
                f'{required["rhs"]:.3f}, reachable [{entry["reachable"][0]:.3f}, {entry["reachable"][1]:.3f}]')
    if reason == 'interaction_region_unreachable':
        return (f'{entry["axis"]} at tick {entry["tick"]} must lie in [{entry["required"][0]:.3f}, {entry["required"][1]:.3f}], '
                f'reachable [{entry["reachable"][0]:.3f}, {entry["reachable"][1]:.3f}]')
    if reason == 'disk_control_relaxation_infeasible':
        return 'no input sequence satisfies the dynamics and these rows, even with acceleration relaxed to a disk'
    if reason in ('entry_against_guide', 'side_behind'):
        return f'enters from its {entry["side"]} side'
    if reason == 'closer':
        return f'{number(entry["need"])} blocks farther from the target, margin {number(entry["margin"])}'
    if reason == 'arrives_away':
        return f'{number(entry["need"])} blocks past the target, margin {number(entry["margin"])}'
    if reason == 'interaction_distance_unreachable':
        return (f'at tick {entry["tick"]} the nearest point is {entry["gap"]:.3f} blocks away, '
                f'travel at most {entry["travelUpperBound"]:.3f}')
    return ', '.join(f'{k} {number(v)}' for k,v in entry.items()
                     if k in ('state','tick','phase','gap','travelUpperBound','dynamicsMargin','constraintMargin'))


def table(header, rows):
    if not rows:
        return []
    return (['| '+' | '.join(header)+' |','|'+'|'.join('---' for _ in header)+'|']+
            ['| '+' | '.join(str(c).replace('|','\\|') for c in row)+' |' for row in rows]+[''])


def support_text(landings):
    spans = []
    for l in landings:
        if spans and spans[-1][0] == l['face'] and spans[-1][2] == l['tick']-1:
            spans[-1][2] = l['tick']
        else:
            spans.append([l['face'],l['tick'],l['tick']])
    text = []
    for face, start, end in spans:
        verb = 'starts on' if start == 0 else 'lands'
        text.append(f'{verb} {face_text(face)} t{start}'+(f', runs to t{end}' if end > start else ''))
    return '; '.join(text) or 'no landing'


def movement_text(m):
    parts = ['jumps at t'+', t'.join(map(str,m['jumps'])) if m['jumps'] else 'no jump',support_text(m['landings'])]
    parts.append('hits the ceiling '+', '.join(f'{face_text(c["face"])} t{c["tick"]}' for c in m['ceilings'])
                 if m['ceilings'] else 'no ceiling hit')
    if m['walls']:
        parts.append(', '.join(wall_text(w) for w in m['walls']))
    if m['cases']:
        parts.append(', '.join(f'{c["case"]} t{c["tick"]}' for c in m['cases']))
    return '; '.join(parts)


def row_owners(repair):
    faces = [(face_text(name),a,c,plane) for _,name,a,c,plane in repair['faceOwners']]
    regions = [(f'{face_text(region["face"])} region',r['mode'],r['cmp'],r['rhs']) for region in repair.get('contactRegions',[])
               for option in region['options'] for r in option]
    return faces+regions


def alternative_text(rows, owners=()):
    if rows is None:
        return '-'
    return rows_text(rows,owners) if rows else 'no avoidance rows'


def repair_lines(repair, goal, request_index):
    """A repaired movement's obstacle checks, decisions, rejected options, solved alternatives and kept choice."""
    lines = []
    prepared = repair['preparedEncounters']
    # Uncertain phases sit at a named case's tick; avoidance leaves them to the scene replay.
    interacting = [e for e in prepared if e['possiblePhases'] or e['uncertain']]
    deferred = sum(1 for e in interacting if not e['possiblePhases'])
    lines += [f'Obstacle checks: {len(prepared)}; {len(prepared)-len(interacting)} cannot touch the player anywhere in '
              f'their segment'+(f'; {deferred} can touch it only at a named step or grind tick, left to scene replay'
                                if deferred else '')+
              '. A check is repeated when the rows chosen so far change what is reachable.','']
    lines += table(['Obstacle','Segment ticks','Possible phases','Already clear','Faces ruled out','Vertical clear','Uncertain'],
        [[e['owner'],f'{e["segment"][0]}-{e["segment"][1]}',phases_text(e['possiblePhases']) or 'none',
          len(e['coveredPhases']),
          '; '.join(f'{f} at {phases_text([x["phase"] for x in e["excludedFaces"] if x["face"] == f])}'
                    for f in sorted({x['face'] for x in e['excludedFaces']})) or 'none',
          phases_text([x['phase'] for x in e['verticalClear']]) or 'none',
          phases_text(e['uncertain']) or 'none'] for e in interacting])
    decisions = sorted({(e['owner'],e['segment'][0],e['segment'][1]) for e in interacting if e['possiblePhases']})
    contact_regions = repair.get('contactRegions',[])
    if decisions or contact_regions:
        lines += ['Decisions:','']+[f'- which sides of {face_text(o)} to keep (segment t{a}-{b})' for o,a,b in decisions]+[
            f'- which of {face_text(r["face"])}\'s {len(r["options"])} rectangles to touch at '
            f't{", t".join(map(str,r["ticks"]))}: '+' or '.join(region_text(o) for o in r['options'])
            for r in contact_regions]+['']
    rejected = repair['screenRejections']
    lines += [f'Options rejected before solving: {len(rejected)}'+
              (' ('+', '.join(f'{n} {CHECKS.get(k,k)}' for k,n in Counter(e['reason'] for e in rejected).most_common())+')' if rejected else '')+'.','']
    lines += table(['#','Decision','Option','Check','Detail'],
        [[i,(face_text(e['encounter'])+('' if e['encounter'].endswith((' region',' walk-off')) else ' sides'))+
            (f' t{e["segment"][0]}' if e['segment'][0] == e['segment'][1] else f' t{e["segment"][0]}-{e["segment"][1]}')
          if e.get('segment') else e.get('encounter','whole branch'),
          (region_text(e['optionRows']) if e['encounter'].endswith('region') else rows_text(e['optionRows'],row_owners(repair)))
          if 'optionRows' in e else 'the rows already selected',
          CHECKS.get(e['reason'],e['reason']),proof_text(e)] for i,e in enumerate(rejected,1)])
    dropped = repair['droppedOptions']
    if dropped:
        lines += [f'Options dropped without solving: {len(dropped)} ('+
                  ', '.join(f'{n} {k}' for k,n in Counter(d['reason'] for d in dropped).most_common())+').','']
        lines += table(['#','Decision','Reason','Option'],
            [[i,f'{face_text(d["owner"])} sides t{d["segment"][0]}-{d["segment"][1]}',
              d['reason'],rows_text(d['rows'],row_owners(repair))]
             for i,d in enumerate(dropped,1)])
    choice = interacting or any(a['rows'] for a in repair['alternatives'])
    lines += [f'Alternatives solved: {len(repair["alternatives"])}. Each combines one surviving option per decision; '
              'the best feasible one is kept.' if choice else
              'No obstacle is in reach, so there is no avoidance choice: the movement was solved once as is.','']
    lines += table(['#','Rows the alternative adds' if choice else 'Rows added','Outcome','Scene validation','Solves'],
        [[i,alternative_text(a['rows'],row_owners(repair)),alternative_outcome(a,request_index),a['validation'] or '-',
          '; '.join(solve_text(s,request_index) for s in a['solves'])]
         for i,a in enumerate(repair['alternatives'],1)])
    timed = [request_index[h]['seconds'] for h in {s['problemHash'] for a in repair['alternatives'] for s in a['solves']}
             if request_index.get(h,{}).get('seconds') is not None]
    if timed:
        lines += [f'Solver time for this movement: {sum(timed):.2f} s over {plural(len(timed),"request")}.','']
    if repair['families']:
        index = {a['branch']:i for i,a in enumerate(repair['alternatives'],1)}
        lines += table(['Family','Switches solved','Best','Not solved'],
            [[f['sides'],'; '.join(family_point(p,index) for p in f['points'] if p['status'] != 'held') or '-',
              next((family_point(p,index) for p in sorted((p for p in f['points'] if p['rank'] is not None),
                                                         key=lambda p:p['rank'])),'none feasible'),
              sum(p['held'] for p in f['points'])] for f in repair['families']])
        lines += [(f'Kept: alternative #{index[repair["kept"]]}' if repair['kept'] in index else 'Kept: none')+'.','']
    for label, branches in (('Unresolved',repair['unresolved']),('Pending',repair['pending'])):
        if branches:
            lines += [f'{label} alternatives (kept for an explicit retry):','']+[f'- {rows_text(b,row_owners(repair))}' for b in branches]+['']
    return lines


RUN_CANDIDATES = dict(anchor='jump onto anchor', ceiling='ceiling jump under', grind='grind under',
                      slab_boost='slab boost onto', corner_jump_cancel='corner jump cancel past', landing='run-off onto',
                      step='step-up onto', scan='run-tick scan', same_face='jump back onto')
RUN_OUTCOMES = dict(dominated='beaten by a kept candidate', unreached='no run count below the bound passed the screens',
                    held='held (does not fit its face)')


def takeoff_text(candidates, numbers):
    """A decision's faster take-off candidates: each kept one with its run ticks and children, the others grouped."""
    def label(c):
        kind, *target = json.loads(c['key'])
        target = [dict(next='to the next anchor',block='to another block').get(t) or face_text(t) for t in target
                  if t is not None]
        fit = [f'(room {c["room"]:.2f} ≤ {NATURAL_FIT_FACTOR:g} × travel {c["travel"]:.2f})'] if 'room' in c else []
        return ' '.join([RUN_CANDIDATES.get(kind,kind)]+target+fit)
    kept = [f'{label(c)} after {plural(c["k"],"run tick")}, landing after {c["total"] if c["total"] is not None else "-"} '
            f'inputs (bound {c["N"] if c["N"] is not None else "-"}) → '+(', '.join(f'node {numbers[n]}' if n in numbers else 'unsolved'
                                                                           for n in c['nodes']) or 'nothing')
            for c in candidates if c['outcome'] == 'kept']
    others = {}
    for c in candidates:
        if c['outcome'] != 'kept':
            others.setdefault(c['outcome'],[]).append(label(c))
    return '; '.join(kept+[f'{RUN_OUTCOMES.get(outcome,outcome)}: '+', '.join(labels) for outcome,labels in others.items()])


def ledger_text(moves, numbers, statuses):
    """An arrival's ledger: each move built from it, with its run ticks, landing, source and node."""
    def text(m):
        runs = f'{plural(m["runTicks"],"run tick")} + ' if m['runTicks'] or not m['jump'] else ''
        if m['jump']:
            via = f' via {face_text(m["via"])}' if m.get('via') else ''
            move = (m.get('case') or 'jump').replace('_',' ')+via
        else:
            move = 'step'
        n = m['node']
        node = f'node {numbers[n]} {statuses[n].replace("_"," ")}' if n in numbers and n in statuses else 'not solved yet'
        source = ', faster take-off' if m['source'] == 'faster_takeoff' else ''
        return f'{runs}{move} onto {face_text(m["face"])} ({m["ticks"]} ticks{source}, {node})'
    return '; '.join(text(m) for m in moves)


def side_variant_lines(records, numbers):
    """A decision's held side variants of a step or slab boost: the forward sides they waited for and how each
    decided. A side whose forward is not solved yet is left out."""
    def node(n):
        return f'node {numbers[n]}' if n in numbers else 'an unsolved node'
    lines = []
    for r in records:
        outcomes = r.get('outcomes')
        if outcomes is None:
            continue
        slack = [(n,side) for n,side in r['forwards'] if outcomes[n] == 'slack']
        if slack:
            text = 'reserved behind '+', '.join(f'{node(n)} (its {side} side row was slack)' for n,side in slack)
            if r['restored']:
                text += '; restored: '+', '.join(f"{node(n)}'s branch died" for n,_ in slack)
        else:
            text = 'promoted: '+', '.join(f"{node(n)}'s {side} side row was tight" if outcomes[n] == 'tight' else
                                          f'{node(n)} failed' for n,side in r['forwards'])
        lines.append(f'- {r["case"].replace("_"," ")} onto {face_text(r["face"])} from its {r["side"]} side: {text}.')
    return ['Side variants:','',*lines,''] if lines else []


def held_move(program):
    """A held program's last move, named by its case and face, else by its last contact's role and face."""
    profile = program['profile']
    if profile.get('caseEvents'):
        event = profile['caseEvents'][-1]
        return dict(move=event['case'].replace('_',' '),face=event.get('face'))
    contact = (profile.get('contactEvents') or [{}])[-1]
    return dict(move=contact.get('role','move'),face=contact.get('face',program.get('terminalSupport')))


def held_backward_lines(records):
    """A decision's backward moves (O10 and the landing rules), held until its other moves and reserves died: why each
    is backward, and whether it came back."""
    lines = [f'- {r["move"]} onto {face_text(r["face"])}: {CHECKS[r["verdict"]["reason"]]} ({proof_text(r["verdict"])})'
             + ('; restored' if r['restored'] else '')+'.' for r in records]
    return ['Held backward moves:','',*lines,''] if lines else []


def tree_lines(tree, request_index, numbers):
    """A frame's decision nodes: an outline, then each node's movement, alternatives and expansion."""
    nodes = tree['nodes']
    local = {n['node'] for n in nodes}
    goal = face_text(tree['goal'])
    def origin(parent):
        return f'node {numbers[parent]}' if parent in local else 'the frame start'
    lines = ['#### Search tree','',
             f'Decision nodes solved: {len(nodes)} ('+', '.join(f'{n} {OUTCOMES.get(k,k)}' for k,n in
                                                              Counter(n['status'] for n in nodes).most_common())+'). '
             f'Prefixes generated: {tree["generated"]}; ruled out by the screens: {tree["screened"]}; rejected by the search '
             f'policy: {tree["policyRejections"]} ({tree["generatedPolicyRejections"]} when generated, '
             f'{tree["policyRejections"]-tree["generatedPolicyRejections"]} when taken from the queue); expanded: '
             f'{tree["expanded"]}; left unexpanded: {tree["unexpanded"]}.','']
    children = {}
    for n in nodes:
        children.setdefault(n['parent'] if n['parent'] in local else None,[]).append(n)
    def outline(parent, depth):
        for n in children.get(parent,[]):
            lines.append('  '*depth+f'- node {numbers[n["node"]]} ({n["status"]}, t{n["start"]}-{n["end"]-1}): {n["steps"]}')
            outline(n['node'],depth+1)
    outline(None,0)
    lines.append('')
    statuses = {n['node']:n['status'] for n in nodes}
    def expansion(solved, pruned, runs, queued, sides, held, built):
        return [f'Solved children: '+(', '.join(f'node {numbers[c["node"]]}' for c in solved) or 'none')+'.',
                f'Children queued but not yet solved: {queued}.',
                'Children pruned when generated: '+(', '.join(f'{n} {CHECKS.get(k,k)}' for k,n in
                                                              Counter(pruned).most_common()) or 'none')+'.',
                *([f'Faster take-offs: {takeoff_text(runs,numbers)}.'] if runs else []),
                *([f'Built from this arrival: {ledger_text(built,numbers,statuses)}.'] if built else []),'',
                *side_variant_lines(sides,numbers),*held_backward_lines(held)]
    lines += ['The frame start\'s expansion:','']+expansion(children.get(None,[]),tree['rootPruned'],tree['rootTakeoffs'],
                                                                 tree['rootQueued'],tree['rootSideVariants'],
                                                                 tree['rootHeldBackward'],tree['rootBuilt'])
    for n in nodes:
        lines += [f'##### Node {numbers[n["node"]]}: {n["steps"]}','',
                  f'From {origin(n["parent"])}. Outcome: {OUTCOMES.get(n["status"],n["status"])}. '
                  f'Inputs t{n["start"]}-{n["end"]-1}, decision depth {n["depth"]}.','']
        if n['repair']:
            lines += repair_lines(n['repair'],goal,request_index)
        if n['status'] == 'feasible' or n['pruned'] or n['takeoffs'] or n['queued'] or n['heldBackward'] or n['built']:
            lines += expansion(children.get(n['node'],[]),n['pruned'],n['takeoffs'],n['queued'],n['sideVariants'],
                               n['heldBackward'],n['built'])
    return lines


def render(report, requests, routes, stop, trees):
    result = report.get('result',report)
    best, dfs = result.get('best'), result['searchState']['dfs']
    replays = report.get('independentReplays') or []
    provenance = report.get('provenance') or {}
    request_index = {r['fingerprint']:r for r in requests}
    by_frame = {}
    for r in routes:
        by_frame.setdefault(r['frame'],[]).append(r)
    route_frame = {r['record']:r['frame'] for r in routes}
    numbers = {}
    for fid, group in by_frame.items():
        for i, r in enumerate(group,1):
            numbers[r['record']] = f'{fid}.{i}'
    by_record = {r['record']:r for r in routes}
    def name(record):
        r = by_record[record]
        landed = r['movement']['landings']
        return f'route {numbers[record]} (lands '+(f'{face_text(landed[-1]["face"])} t{landed[-1]["tick"]}' if landed else 'nowhere')+')'
    node_numbers, node_requests = {}, {}
    for fid, tree in trees.items():
        for i, n in enumerate(tree['nodes'],1):
            node_numbers[n['node']] = f'{fid}.{i}'
            for a in (n['repair'] or {}).get('alternatives',[]):
                for s in a['solves']:
                    node_requests.setdefault(s['problemHash'],[]).append(f'node {fid}.{i}')
    children = {}
    for fid, group in by_frame.items():
        parent = group[0]['parent']
        if parent is not None:
            children.setdefault(route_frame.get(parent),[]).append(fid)
    termination = result['termination']
    lines = [f'# Solve report', '',
             f'Source revision `{provenance.get("sourceRevision",report.get("sourceRevision","unknown"))}`'
             +(f', command `{" ".join(provenance["command"][1:])}`' if provenance.get('command') else '')+'.', '',
             '## Outcome', '']
    lines += table(['Measure','Value'],[
        ['Best route ticks',best['plan']['ticks'] if best else 'none'],
        ['Best objective',best['candidate']['objective'] if best else 'none'],
        ['First full solution',f'{dfs.get("firstFullSolutionSeconds"):.1f} s' if dfs.get('firstFullSolutionSeconds') is not None else 'none'],
        ['Search ended',f'{result["elapsedSeconds"]:.1f} s, `{termination}`'
                        +(f' ({result["message"]})' if result.get('message') else '')],
        ['Solver requests / worker launches',f'{result["work"].get("solverCalls")} / {result["work"].get("workerLaunches")}'],
        *([['Frame-end re-solves',f'{result["work"]["frameEnds"]}, {result["work"]["frameEndRejections"]} rejected, '
                                  f'{result["work"]["frameEndIpoptCalls"]} IPOPT calls']] if 'frameEnds' in result['work'] else []),
        ['Expanded prefixes',result.get('expandedPrefixes')],
        ['Independent replays',f'{sum(v["passed"] for v in replays)}/{len(replays)} passed' if replays else 'not run']])
    lines += [f'The search {TERMINATIONS.get(termination,"ended with `"+termination+"`")}. '
              'A timeout or an unknown solve is not an infeasibility or optimality certificate.','',
              '## Why the search stopped','']
    if stop['suspendedFrames']:
        lines += ['Frames left suspended (not fully explored):','']
        lines += table(['Frame','Goal','Routes','Unresolved alternatives','Pending alternatives'],
                       [[f['frame'],face_text(f['goal']),f['records'],f['unresolvedBranches'],f['pendingBranches']]
                        for f in stop['suspendedFrames']])
    else:
        lines += ['No frame was left suspended.','']
    if stop['unknownRequests']:
        lines += ['Solver requests without a solution:','']
        lines += table(['Request','Solver status','Counted as','Owning routes or nodes'],
                       [[r['index'],f'{solver(r)} {r["workerStatus"]}' if r['workerStatus'] else None,
                         counted_as(r) or 'unknown',
                         ', '.join([f'{name(o["record"])}, {o["node"]}' for o in r['owners']]+
                                   sorted(set(node_requests.get(r['fingerprint'],[])))) or 'none kept']
                        for r in stop['unknownRequests']])
    if stop['oracleRejectedRoutes']:
        lines += ['Routes closed because every alternative is infeasible (IPOPT local or a pre-solve proof): '+
                  ', '.join(name(o['record']) for o in stop['oracleRejectedRoutes'])+'.','']
    relaxation = (result.get('interactionGate') or {}).get('relaxation')
    if relaxation is not None:
        screens = relaxation.get('screen', {})
        lines += [f'Disk-relaxation pre-checks: {screens.get("solved", 0)} solved ({screens.get("cacheHits", 0)} more from cache), '
                  f'{screens.get("infeasible", 0)} proved infeasible.','']
    names = block_names((result.get('task') or {}).get('scene'))
    if names:
        lines += ['## Blocks','','Collision boxes in world coordinates, exact.','']
        lines += table(['Block','X','Y','Z'],
                       [[name.upper()]+[f'[{box[i]}, {box[i+3]}]' for i in range(3)] for box,name in names.items()])
    lines += ['## Route tree','','Each frame extends one parent route to the next anchor. Route `F.N` is route N of frame F.','']
    def tree(fid, depth):
        group = by_frame[fid]
        counts = Counter(r['node'] for r in group)
        lines.append('  '*depth+f'- Frame {fid} → {face_text(group[0]["goal"])}: {plural(len(group),"route")} ('+
                     ', '.join(f'{n} {k}' for k,n in counts.items())+')'+
                     (f', from {name(group[0]["parent"])}' if group[0]['parent'] in by_record else ''))
        for child in sorted(children.get(fid,[])):
            tree(child, depth+1)
    for fid in sorted(f for f,g in by_frame.items() if g[0]['parent'] is None or route_frame.get(g[0]['parent']) is None):
        tree(fid, 0)
    lines += ['','## Partial routes','',
              'How to read the sections below:','',
              '- **Movement**: the fixed part of a route, its jumps and landings. Routes sharing a movement differ only in '
              'which side of each obstacle they pass.',
              '- **Rows** read `obstacle: axis ≥/≤ value at ticks`, on the player\'s centre at the start of each tick, so a '
              'block edge appears shifted by the 0.3 half-width (`B7 X+` at 730 is `X ≥ 730.3`). '
              'The prefix names the obstacle whose side the row keeps; a plane shared by two faces names both.',
              '- **Obstacle**: a face the route hits, named by its blocks and side like `B6+B7 Z-` (touching blocks '
              'share one face; a top face is named by its blocks alone, `B2`). '
              '**Obstacle check**: every obstacle is paired with every landing segment (the ticks from one landing or jump '
              'to the next). A ground tick on a block is its own segment.',
              '- **Phase**: one sweep of one tick. Minecraft moves the player along Y, then X, then Z each tick and checks '
              'collisions per sweep, so `56X` is the X sweep of input 56.',
              '- **Already clear**: phases where the player\'s reach box cannot touch the obstacle. **Possible phases**: '
              'where it can, so a side must be chosen. **Faces ruled out**: sides the player cannot be on at that phase. '
              '**Vertical clear**: phases where the player is certainly above or below it. **Uncertain**: phases decided '
              'by a named step or grind contact the model cannot settle, left to replay.',
              '- **Sides** (`X+`, `Z-`, a corner such as `X+Z+`, `over`, `under`) are the largest free rectangles around '
              'an obstacle at the player\'s height. A side never runs through a neighbouring block, and a face two flush '
              'blocks share is one side. Sides change when the player rises above or drops below one of the blocks.',
              '- **Decision**: one thing to choose, either the sides to keep around one obstacle or which rectangle of a '
              'contacted face to touch (a face a neighbour clips or two touching blocks merge into one can have '
              'several). **Option**: one choice for one decision. **Alternative**: one '
              'surviving option per decision, combined. Each leg keeps its best feasible alternative.',
              '- **Family**: alternatives that differ only in when the route switches sides of an obstacle. A switch is '
              'named by the input whose sweep first uses the new side, so that side\'s rows start at the next tick. '
              'The climb solves one switch input, then its neighbours, and stops when neither is better; the inputs it '
              f'never needed are counted as not solved. **Queued**: up to {QUEUED_LIMIT} other top alternatives within '
              f'{QUEUED_GAP} blocks of the best (same ticks) become candidates of their own, tried after it.',
              '- Request numbers index `requests.json`.','']
    excluded = generator_exclusions(result)
    goals = {f['id']: f['goal']['face'] for f in frames(result['searchState'])}
    for fid in sorted(set(by_frame)|set(trees)|{f for f in excluded if f is not None}):
        if fid not in by_frame:
            lines += [f'### Frame {fid}: reach {face_text(goals.get(fid,"?"))}, no route','']+exclusion_lines(excluded.get(fid,[]))
            lines += tree_lines(trees[fid],request_index,node_numbers) if fid in trees else []
            continue
        group = by_frame[fid]
        first = group[0]
        lines += [f'### Frame {fid}: reach {face_text(first["goal"])}'+
                  (f' from {name(first["parent"])}' if first['parent'] in by_record else ' from the start'),'']
        if first['parent']:
            names = Counter(r.get('name','') for r in first['inheritedRows'])
            lines += [f'Inherited {plural(len(first["inheritedRows"]),"constraint row")} from the parent\'s solved route ('+
                      ', '.join(f'{n} {k or "unnamed"}' for k,n in names.most_common())+
                      f'); starting facings seeded from it: {"yes" if first["seededFacings"] else "no"}.','']
        lines += exclusion_lines(excluded.get(fid, []))
        for owner in (r for r in group if r['repair']):
            repair = owner['repair']
            members = [r for r in group if r['repairOwner'] == owner['record']]
            goal = face_text(first['goal'])
            lines += [f'#### Movement: {movement_text(owner["movement"])}','',
                      ('This movement produced one route.' if len(members) == 1 else
                       f'{len(members)} routes use this movement: same jumps and landings, different sides of the obstacles.'),'']
            lines += table(['Route','Outcome','Solved ticks','Objective','Accepted avoidance rows'],
                [[numbers[r['record']],r['node'],r['solvedTicks'] if r['solvedTicks'] is not None else '-',
                  number(r['objective']) if r['objective'] is not None else '-',
                  alternative_text(r['acceptedAlternative'],row_owners(repair))] for r in members])
            lines += [f'Route {numbers[r["record"]]}: {r["deferred"]}.' for r in members if r.get('deferred')]
            lines += [''] if any(r.get('deferred') for r in members) else []
            lines += repair_lines(repair,goal,request_index)
        follow = sorted(children.get(fid,[]))
        if follow:
            lines += ['Next partial solves built from this frame: '+
                      ', '.join(f'frame {c} from {name(by_frame[c][0]["parent"])}' for c in follow)+'.','']
        lines += tree_lines(trees[fid],request_index,node_numbers) if fid in trees else []
    if None in excluded:
        lines += ['### Generator checks outside the frames','']+exclusion_lines(excluded[None])
    return '\n'.join(lines)+'\n'


def write(directory, report, requests):
    state = report.get('result',report)['searchState']
    owners = request_owners(state)
    for request in requests:
        request['owners'] = owners.get(request['fingerprint'],[])
    scene = (report.get('result',report).get('task') or {}).get('scene')
    routes = route_trace(state,scene)
    trees = node_trace(state,scene)
    stop = stop_report(state,requests)
    save(Path(directory)/'routes.json',routes)
    save(Path(directory)/'nodes.json',trees)
    (Path(directory)/'report.md').write_text(render(report,requests,routes,stop,trees))
    return stop


def main():
    parser = argparse.ArgumentParser(description='Write routes.json, nodes.json and report.md for a finished solve.')
    parser.add_argument('source',type=Path,help='profiled run directory, or a saved solve report')
    parser.add_argument('--output',type=Path,help='directory for routes.json, nodes.json and report.md (default: the run directory)')
    parser.add_argument('--report-tool',type=Path,default=REPORT_TOOL,help='the pkc_report executable')
    args = parser.parse_args()
    run_dir = args.source if args.source.is_dir() else None
    report = read_report(run_dir/'report.json.gz' if run_dir else args.source, args.report_tool)
    requests_path = run_dir/'requests.json' if run_dir else None
    requests = json.loads(requests_path.read_text()) if requests_path and requests_path.exists() else []
    output = args.output or run_dir or args.source.parent
    output.mkdir(parents=True,exist_ok=True)
    write(output,report,requests)
    print(output/'report.md')


if __name__ == '__main__':
    main()
