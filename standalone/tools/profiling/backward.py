"""The readable report of a backward solve (pkc_solve --search backward): report.md on one page, and routes.json with the
answer tick by tick. The search has no tree of partial routes, so there is no nodes.json."""

from pathlib import Path

from tools.profiling.trace import block_names, face_text, number, plural, save, table, ticks_text

ENDINGS = dict(first_feasible='it found a route that works',
               search_exhausted='nothing was left to try',
               deadline='out of time',
               numerical_call_limit='out of solver calls',
               cancelled='it was cancelled')
OPEN_REASONS = dict(not_proven='a way past every wall, but no answer at full strength',
                    undecided='its repair ended without an answer')
UNDECIDED = dict(out_of_tries='out of tries', moves_dont_compose="its moves don't make one program",
                 unplanned_step='the game steps up where no step is planned', scene_collision='the replay goes elsewhere without a face in the way',
                 scene_query='the replay failed')


UNDECIDED_SHOWN = 10


def undecided_text(repairs, solves):
    """What the undecided repairs of one run of moves cost. A list may have several such runs in it and is counted for each."""
    why, tick = repairs['why'], repairs['firstTick']
    out = (f'- Undecided: {plural(repairs["repairs"], "repair")} of "{repairs["moves"]}" '
           +('ran out of tries' if why == 'out_of_tries' else f'ended without an answer, {UNDECIDED.get(why, why)}')
           +('' if tick is None else f' (first on tick {tick})')+f' ({repairs["solves"]:,} solves).')
    if not repairs['lists']:
        return out+' No list was followed with them.'
    share = 100*repairs['listSolves']/max(1, solves)
    return out+(f' {repairs["lists"]:,} {"list was" if repairs["lists"] == 1 else "lists were"} followed with them '
                f'({repairs["listSolves"]:,} solves, {share:.0f}% of all).')


def place_text(place):
    height = place.get('keepsHeight')
    return face_text(place['face'])+(f' (height kept at {height:.3f})' if height is not None else '')


def move_text(name):
    jump, under, face = name.partition(' under ')
    return jump+under+face_text(face) if under else name


def route_rows(moves, candidate, anchors):
    """One row a move, run ticks in a row on one place together: ticks, move, onto, where it starts, speed, anchors."""
    earliest, rows, i = {a['face']: a['earliestTick'] for a in anchors[1:]}, [], 0
    while i < len(moves):
        last = i
        while moves[i]['run'] and last+1 < len(moves) and moves[last+1]['run'] and moves[last+1]['to'] == moves[i]['to']:
            last += 1
        begin, end = moves[i]['ticks'][0], moves[last]['ticks'][1]
        x, z = candidate['positions'][begin]
        vx, vz = candidate['velocity'][begin]
        visits = [v for m in moves[i:last+1] for v in m['visits'] if v['face'] in earliest]
        rows.append([f'{begin}–{end}', f'run {end-begin}' if moves[i]['run'] else move_text(moves[i]['name']), place_text(moves[i]['to']),
                     f'{x:.3f}, {z:.3f}', number((vx*vx+vz*vz)**.5),
                     ', '.join(f'{face_text(v["face"])} at {v["tick"]}, earliest {earliest[v["face"]]}' for v in visits)])
        i = last+1
    return rows


def wall_rows(constraints):
    """The faces the answer's repair kept the player off, and the ticks."""
    ticks = {}
    for row in constraints:
        name = (row.get('name') or '').removeprefix('avoidance:')
        blocks, floor, _ = name.partition(' floor ')
        ticks.setdefault(f'the missing floor of {face_text(blocks)}' if floor else face_text(name), set()).add(row['t1'])
    return [[name, ticks_text(sorted(at))] for name, at in ticks.items()]


def outcome_lines(result, replays):
    search, best = result['backwardSearch'], result.get('best')
    seconds, open_routes = search['seconds'], search['openRoutes']
    ticks, total = best['plan']['ticks'] if best else None, search['totalTicks']
    passed = f'{sum(v["passed"] for v in replays)}/{len(replays)} passed' if replays else 'not run'
    ended = ENDINGS.get(result['termination'], f'`{result["termination"]}`')+(f' ({result["message"]})' if result.get('message') else '')
    lines = ['## Outcome', '']+table(['Measure', 'Value'], [
        ['Best route ticks', ticks if best else 'none'],
        ['Search ended', f'{result["elapsedSeconds"]:.1f} s, {ended}'],
        ['Time spent', f'setup {seconds["setup"]:.1f} s, repairing rows of moves {seconds["repair"]:.1f} s, '
                       f'whole routes at full strength {seconds["fullStrength"]:.1f} s'],
        ['Solver calls', f'{result["work"].get("solverCalls")}, of which {result["work"].get("frameEnds")} at full strength'],
        ['Independent replays', passed]])
    doubts = []
    if open_routes:
        doubts.append(f'{plural(len(open_routes), "whole route")} of at most as many ticks {"is" if len(open_routes) == 1 else "are"} not settled')
    if best:
        lines += ['Routes are tried by their fewest possible ticks, so no faster one worked. '
                  +('It is no proof that none exists: '+'; '.join(doubts)+'.' if doubts else 'It is still no proof that none exists.'), '']
    elif result['termination'] == 'search_exhausted':
        lines += ['No route works among the moves the search makes.'+(' Still open: '+'; '.join(doubts)+'.' if doubts else ''), '']
    elif total:
        lines += [f'Every row of moves that could end in fewer than {plural(total, "tick")} was tried, and no route worked.', '']
    else:
        lines += ['It stopped in the setup, before any row of moves was tried.', '']
    return lines


def render(report):
    result = report.get('result', report)
    search, best = result['backwardSearch'], result.get('best')
    provenance = report.get('provenance') or {}
    lists, whole = search['lists'], search['wholeRoutes']
    lines = ['# Solve report: backward search', '',
             f'Source revision `{provenance.get("sourceRevision", "unknown")}`'
             +(f', command `{" ".join(provenance["command"][1:])}`' if provenance.get('command') else '')+'.', '']
    lines += outcome_lines(result, report.get('validation') or [])
    if best:
        lines += ['## The route', '']+table(
            ['Ticks', 'Move', 'Onto', 'Starts at X, Z', 'Speed', 'Anchor'],
            route_rows(search['route'], best['candidate'], search['anchors']))
        lines += ['An anchor\'s earliest tick ignores the scene and starts each stretch as well as possible: no route is sooner, '
                  'but that one may not exist either. `routes.json` has every tick.', '']
        walls = wall_rows(best['route'].get('constraints') or [])
        lines += ['Walls and missing floor it is kept off:', '']+table(['Face', 'Ticks'], walls) if walls else ['It meets no wall.', '']
    else:
        lines += ['## Anchors', '']+table(['Anchor', 'Earliest tick'],
            [[face_text(a['face']), a['earliestTick'] if a['earliestTick'] is not None else 'never'] for a in search['anchors'][1:]])
    if search['openRoutes']:
        lines += ['## Whole routes not settled', '', 'The full-strength solve can miss an answer, so these may still be possible.', '']
        lines += table(['Ticks', 'Why', 'Moves'], [[r['ticks'], OPEN_REASONS[r['reason']], r['moves']] for r in search['openRoutes']])
    lines += ['## What was tried', '',
              'A row of moves runs from some place to the goal and may start anywhere on it, as fast as a player can get there.', '']
    lines += table(['Measure', 'Value'], [
        ['Moves', f'{search["moves"]} between {search["places"]} places, {search["movesThatHitAlone"]} of them always hit even alone'],
        ['Rows of moves tried', lists['tried']],
        ['Whole routes tried', f'{sum(whole.values())}: {whole["work"]} worked, {whole["open"]} not settled, {whole["impossible"]} impossible at full strength, {whole["hit"]} always hit'
                               +(f', {whole["notAllowed"]} with a first jump the case does not allow' if whole['notAllowed'] else '')],
        ['Solves / scene checks', f'{search["solves"]} / {search["sceneChecks"]}']])
    columns = ('clear', 'impossible', 'hits', 'undecided')
    lines += ['The rows by the face they start on:', '']+table(
        ['Face', 'Clear', 'Impossible', 'Always hit', 'Undecided (kept)'],
        [[face_text(f['face'])]+[f[c] for c in columns] for f in search['byFace']]
        +[['**All**']+[sum(f[c] for f in search['byFace']) for c in columns]])
    if undecided := search.get('undecidedRepairs'):
        lines += ['Repairs without an answer, the dearest first:', '']+[undecided_text(u, search['solves']) for u in undecided[:UNDECIDED_SHOWN]]
        if more := undecided[UNDECIDED_SHOWN:]:
            lines += [f'- {plural(sum(u["repairs"] for u in more), "more repair")} of {plural(len(more), "other run")} of moves ({sum(u["solves"] for u in more):,} solves).']
        lines += ['']
    names = block_names((result.get('task') or {}).get('scene'))
    if names:
        lines += ['## Blocks', '', 'Collision boxes in world coordinates, exact.', '']+table(
            ['Block', 'X', 'Y', 'Z'], [[name.upper()]+[f'[{box[i]}, {box[i+3]}]' for i in range(3)] for box, name in names.items()])
    return '\n'.join(lines)


def answer_ticks(result):
    """The answer as one entry a tick; the last is where it ends."""
    best, moves = result['best'], result['backwardSearch']['route']
    candidate, profile = best['candidate'], best['movementProgram']['profile']
    out = []
    for t, (x, z) in enumerate(candidate['positions']):
        entry = dict(tick=t, position=[x, profile['position'][t], z], onGround=profile['grounded'][t])
        if t < len(candidate['yaw']):
            move = next(i for i, m in enumerate(moves) if m['ticks'][0] <= t < m['ticks'][1])
            entry.update(velocity=candidate['velocity'][t], yaw=candidate['yaw'][t], jump=profile['jump'][t], move=move)
        out.append(entry)
    return out


def write(directory, report):
    result = report.get('result', report)
    search = result['backwardSearch']
    save(Path(directory)/'routes.json', dict(
        answer=dict(moves=search['route'], ticks=answer_ticks(result),
                    facings='the solver\'s own, not exact enough to play') if result.get('best') else None,
        openRoutes=search['openRoutes']))
    (Path(directory)/'report.md').write_text(render(report)+'\n')
    return dict(ending=result['termination'], totalTicks=search['totalTicks'], openRoutes=len(search['openRoutes']))
