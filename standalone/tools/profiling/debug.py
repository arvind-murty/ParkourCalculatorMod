"""Read the debug events of a run's search records (pkc_solve --records RECORDS.jsonl --debug).

    python -B -m tools.profiling.debug RECORDS.jsonl [--frame N] [--node PREFIX] [--candidate PREFIX] [--kind K ...]
        [--face NAME] [--tick N] [--states LO:HI]

One block per matching event, in record order: where it happened and the program's inputs ("run N, jump N onto F"),
then what the repair saw or decided (docs/design/SEARCH_RECORDS.md#debug-events). A solve or confirmation with a
trajectory also gets x, z and y per state over --states, or 4 states either side of its hit tick. --face keeps events
that name the face (a hit, an encounter, a row); --tick keeps events whose hit or rows are at that tick.
"""
import argparse
import json
from pathlib import Path

from tools.profiling.trace import face_text, rows_text

KINDS = ('solve', 'confirmation', 'climb', 'reopen', 'walk', 'decision', 'encounter', 'option')
AXES = 'XYZ'
PHASES = ('Y', 'X', 'Z')  # a phase index's move: 3 * tick + this index


def load(path):
    return [e for e in map(json.loads, Path(path).read_text().splitlines()) if e['event'] == 'debug']


def short(key):
    return key[:8] if key else '-'


def inputs_text(event):
    """The program as run and jump lengths: a jump lasts from its take-off tick to its landing, take-off included."""
    jumps, grounded = set(event['jumps']), set(event['grounded'])
    landings = {state: face for state, face, axis, direction in event['contacts'] if axis == 1 and direction == -1}
    parts, t, run = [], 0, 0
    while t < event['ticks']:
        if t in jumps:
            if run:
                parts.append(f'run {run}')
                run = 0
            end = next((g for g in range(t + 1, event['ticks']) if g in grounded), event['ticks'])
            face = landings.get(end)
            parts.append(f'jump {end - t}' + (f' onto {face_text(face)}' if face else ''))
            t = end
        else:
            run += t in grounded
            t += 1
    if run:
        parts.append(f'run {run}')
    return f'{event["ticks"]} ticks: ' + ', '.join(parts)


def named_rows(rows):
    """Rows grouped by the face that owns them, to 4 decimals (an avoidance row sits 0.0001 off its face)."""
    groups = {}
    for row in rows:
        groups.setdefault(row.get('name', '').partition(':')[2], []).append(row)
    return '; '.join((face_text(name) + ': ' if name else '') + rows_text(group, digits=4)
                     for name, group in groups.items()) or 'none'


def hit_text(hit):
    x, y, z = hit['position']
    return f'{face_text(hit["face"])} in tick {hit["tick"]} (stretch from {hit["begin"]}) at ({x:.6f}, {y:.6f}, {z:.6f})'


def check_text(check):
    """A scene check that clipped: the face, the tick and phase, and where the move stopped."""
    if not check.get('face'):
        return 'clean' if check.get('feasible') else f'failed: {check.get("reason")}'
    x, y, z = check['position']
    text = (f'{face_text(check["face"])} in tick {check["tick"]} phase {AXES[check["axis"]]} '
            f'at ({x:.6f}, {y:.6f}, {z:.6f})')
    return text + (f', deferred after {face_text(check["deferred"])}' if check.get('deferred') else '')


def rank_text(rank):
    return f'{rank[0]} ticks, {rank[1]:.6f}'


def branch_lines(event):
    head = f'  branch {short(event["branch"])}'
    if 'family' in event:
        head += f'  family {short(event["family"])}  switches {event["switches"]}  origin {short(event["origin"])}'
    lines = [head, f'  rows: {named_rows(event["rows"])}']
    if event.get('inherited'):
        lines.append(f'  inherited avoidance rows: {named_rows(event["inherited"])}')
    return lines


def outcome_lines(event):
    lines = [f'  {event["status"]} / {event["termination"]} -> {event["outcome"]}']
    if 'objective' in event:
        lines[0] += f', objective {event["objective"]:.9f}'
    if event.get('hit'):
        lines.append(f'  hit: {hit_text(event["hit"])}' + ('  (repeat: pruned)' if event.get('repeat') else ''))
    elif event.get('repeat'):
        lines.append('  repeat: the same face, tick and cover rectangle again in this path (pruned)')
    if event.get('sceneCheck'):
        lines.append(f'  scene check: {check_text(event["sceneCheck"])}')
    if event.get('reason'):
        lines.append(f'  reason: {event["reason"]}')
    if event.get('outcome') == 'none':
        lines.append(f'  proven infeasible: {event["proven"]}, oracle rejected: {event["oracleRejected"]}')
    if 'slack' in event:
        lines.append(f'  slack switches: {event["slack"]}')
    if event.get('alarmTicks'):
        lines.append(f'  alarm ticks: {event["alarmTicks"]}')
    return lines


def slack_lines(event):
    """How far inside its bound the trajectory keeps each horizontal row it carries (negative: broken)."""
    if 'positions' not in event:
        return []
    out = []
    for row in event['rows'] + event.get('inherited', []):
        if row['mode'] not in ('X', 'Z') or row['t1'] >= len(event['positions']):
            continue
        value = event['positions'][row['t1']][0 if row['mode'] == 'X' else 1]
        slack = row['rhs'] - value if row['cmp'] == 'LE' else value - row['rhs']
        out.append(f'{named_rows([row])}: {slack:.6f}')
    return ['  row slack: ' + '; '.join(out)] if out else []


def states_lines(event, states):
    if 'positions' not in event:
        return []
    if states is None:
        hit = event.get('hit') or (event.get('sceneCheck') or {})
        if hit.get('tick') is None:
            return []
        states = (hit['tick'] - 4, hit['tick'] + 4)
    lo, hi = max(states[0], 0), min(states[1], len(event['positions']) - 1)
    lines = ['  state         x          z          y']
    for s in range(lo, hi + 1):
        x, z = event['positions'][s]
        y = event['y'][s] if event.get('y') else None
        lines.append(f'  {s:5d} {x:10.6f} {z:10.6f} ' + (f'{y:10.6f}' if y is not None else '         -'))
    return lines


def solve_lines(event, states):
    lines = branch_lines(event) + outcome_lines(event) + slack_lines(event)
    if 'ticks' in event:
        lines.append(f'  inputs: {inputs_text(event)}')
    return lines + states_lines(event, states)


def confirmation_lines(event, states):
    lines = branch_lines(event) + [f'  relaxed objective {event["relaxedObjective"]:.9f}'] + outcome_lines(event)
    return lines + slack_lines(event) + states_lines(event, states)


def climb_lines(event, states):
    source = f'hit point {short(event["source"])}' if event['source'] else 'the root generator'
    lines = [f'  family {short(event["family"])} from {source}'
             + ('  (forward only)' if event['forward'] else '')]
    for m in event['members']:
        objective = f'{m["objective"]:.9f}' if m['objective'] is not None else '-'
        lines.append(f'    switches {m["switches"]}: {m["status"]}, objective {objective}, slack {m["slack"]}')
    lines.append(f'  best {event["best"]}, visits {event["visit"] or "none"}'
                 + (', done' if event['done'] else ''))
    for s in event['skipped']:
        lines.append(f'  no back step on switch {s["switch"]} ({s["reason"]})')
    return lines


def reopen_lines(event, states):
    lines = [f'  family {short(event["family"])}, hit point {short(event["hitPoint"])} at switches {event["switches"]}, '
             f'switch {event["switch"]}']
    lines += [f'  asked by {named_rows(rows)}' for rows in event['added']]
    for r in event['reserves']:
        alone = f'{rank_text(r["rank"])}{"" if r["competes"] else ", too far behind"}' if r['rank'] else 'no path'
        then = ('' if not r['competes'] else
                ', no path past the hit' if not r['path'] else f', {"tight" if r["tight"] else "loose"} past the hit')
        lines.append(f'  switches {r["switches"]}: {alone}{then}')
    lines.append(f'  opens {event["opened"] or "none"}')
    return lines


def walk_lines(event, states):
    lines = []
    for i, p in enumerate(event['order'], 1):
        confirmed = ('unconfirmed' if 'confirmed' not in p else 'no confirmed point' if p['confirmed'] is None
                     else f'confirmed {p["confirmed"]:.9f}')
        lines.append(f'  {i}. {short(p["branch"])} relaxed {p["objective"]:.9f}'
                     + (f', alarmed, {confirmed}' if p['alarmed'] else '') + f'  rows: {named_rows(p["rows"])}')
    lines.append(f'  examined {event["examined"]}, stopped: {event["stop"]}, incumbent {short(event["incumbent"])}')
    return lines


def decision_lines(event, states):
    def point(p):
        return f'{short(p["hitPoint"])} ({hit_text(p["hit"])}; {rank_text(p["rank"])}, from {short(p["origin"])})'
    lines = ['  top clean points: ' + ('; '.join(rank_text(t['rank']) for t in event['top']) or 'none')]
    lines += [f'  candidate {point(p)}' for p in event['candidates']]
    lines += [f'  dropped {point(p)}' for p in event['dropped']]
    lines.append(f'  expands {short(event["next"])}' if event['next'] else '  expands nothing')
    return lines


def opening_text(corner):
    """The opening of the hit face a corner goes through: past its end toward - or +, or one of its gaps."""
    direction = corner['direction']
    return f'past the {"+" if direction > 0 else "-"} end' if direction else f'through gap {corner["ordinal"]}'


def encounter_lines(event, states):
    faces = ', '.join(map(face_text, event['faces']))
    lines = [f'  {faces} hit in tick {event["hitTick"]}, stretch {event["stretch"][0]}-{event["stretch"][1]}, '
             f'switch window {event["window"]}, start {event["start"]}' + (', forward only' if event['forward'] else '')]
    if event.get('run'):
        first, last = event['run']
        lines.append(f'  stay back run: tick {first // 3} phase {PHASES[first % 3]} to tick {last // 3} phase '
                     f'{PHASES[last % 3]}')
    if event.get('stayBackStop'):
        stop = event['stayBackStop']
        lines.append(f'  stay back not built: {stop["reason"]} at tick {stop["phase"] // 3} phase '
                     f'{PHASES[stop["phase"] % 3]}')
    if event.get('rehit'):
        r = event['rehit']
        lines.append(f'  re-hit: extends the corner onto {face_text(r["onto"])} held through state {r["held"]}')
    if event.get('turnedOnto'):
        t = event['turnedOnto']
        lines.append(f'  holds {faces}\'s side after {face_text(t["corner"])}\'s corner, from state {t["held"] + 1}')
    for i, o in enumerate(event['options'], 1):
        kind = o['kind'] + (f' {opening_text(o)}' if 'direction' in o else '')
        lines.append(f'  {i}. {kind}' + (f' at t{o["tick"]}' if 'tick' in o else '') + (' (start)' if o['start'] else '')
                     + f', cost {o["cost"]:.6f}: {named_rows(o["rows"])}')
    for c in event.get('cornersRuledOut', []):
        lines.append(f'  ruled out by reachability: corner {opening_text(c)} at t{c["tick"]}: {named_rows(c["rows"])}')
    return lines


def option_lines(event, states):
    return [f'  {", ".join(map(face_text, event["faces"]))}: {event["fate"]}: {named_rows(event["rows"])}']


LINES = dict(solve=solve_lines, confirmation=confirmation_lines, climb=climb_lines, reopen=reopen_lines,
             walk=walk_lines, decision=decision_lines, encounter=encounter_lines, option=option_lines)


def rows_of(event):
    return event.get('rows', []) + [row for rows in event.get('added', []) for row in rows]


def faces_of(event):
    names = set(event.get('faces', []))
    for hit in (event.get('hit'), event.get('sceneCheck')):
        if hit and hit.get('face'):
            names.add(hit['face'])
    for p in event.get('candidates', []) + event.get('dropped', []):
        names.add(p['hit']['face'])
    for row in rows_of(event):
        names.add(row.get('name', '').partition(':')[2])
    return names


def ticks_of(event):
    ticks = {r['t1'] for r in rows_of(event)}
    for hit in (event.get('hit'), event.get('sceneCheck')):
        if hit and hit.get('tick') is not None:
            ticks.add(hit['tick'])
    if 'hitTick' in event:
        ticks.add(event['hitTick'])
    return ticks


def matches(event, args):
    return ((args.frame is None or event['frame'] == args.frame)
            and (args.node is None or (event['node'] or '').startswith(args.node))
            and (args.candidate is None or event['candidate'].startswith(args.candidate))
            and (not args.kind or event['kind'] in args.kind)
            and (args.face is None or args.face in faces_of(event))
            and (args.tick is None or args.tick in ticks_of(event)))


def text(event, states=None):
    where = f'node {short(event["node"])}' if event['node'] else 'leg solve'
    head = f'{event["kind"]}  frame {event["frame"]}  {where}  candidate {short(event["candidate"])}'
    return '\n'.join([head] + LINES[event['kind']](event, states))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path)
    parser.add_argument('--frame', type=int)
    parser.add_argument('--node', help='decision node id prefix')
    parser.add_argument('--candidate', help='program candidate id prefix')
    parser.add_argument('--kind', nargs='+', choices=KINDS)
    parser.add_argument('--face', help='a face name as the records spell it, e.g. "b7 Z-"')
    parser.add_argument('--tick', type=int)
    parser.add_argument('--states', help='LO:HI, the states of each trajectory to print')
    args = parser.parse_args()
    states = tuple(map(int, args.states.split(':'))) if args.states else None
    for event in load(args.records):
        if matches(event, args):
            print(text(event, states))
            print()


if __name__ == '__main__':
    main()
