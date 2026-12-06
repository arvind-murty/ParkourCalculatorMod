"""Training labels from exhausted oracle runs: one row per solved decision node and per anchor arrival.

python research/learned-search/labels.py unpack OUT_DIR SET=GLOB...
python research/learned-search/labels.py label OUT_DIR

`unpack` reads each run's `report.json.gz` (GLOB matches `summary.json` files) and keeps only runs that ended
`exhausted` with a route. Per run it writes `OUT_DIR/runs/<set>/<run>.json.gz`: the frames with their solved nodes
(parent, depth, status, program), anchor arrivals (records, with their witness's solved track), exclusions, the
parents of every decision (`decisionParents`, which also holds decisions never solved) and minimum-run
bookkeeping, plus the route's ticks and the initial state. It is a format converter only, for the Python prototype;
it recomputes nothing.

`label` writes `OUT_DIR/labels.jsonl` from the unpacked runs. In a frame the solved nodes form a tree; each record
is an arrival at the frame's anchor, hanging under the nearest solved node above it, or under the frame's start
when there is none. The search reopens a frame from another arrival of the frame before it when it looks for a better
route, so frames repeat by index. A record is used when a later frame starts from it, or when it is the route's
final arrival; it reaches the goal when it is a feasible arrival in a last-index frame or starts a frame with a
record that does. Per row (the row is the node or record itself, or any of its ancestors in the frame):
- `useful`: has a used record of its frame below it.
- `reachesGoal`: has a record that reaches the goal below it.
- `onRoute`: has a record of the run's best route below it.
- `chosen`: the row is the frame's chosen record (below).
- `subtreeSolves`: node solves in the subtree, the row included: its solved nodes plus the candidates whose solve
  was infeasible (exclusions with reason `disk_control_relaxation_infeasible`); `subtreeScreened`: the other
  exclusions (screens, no solve). Each record is one solve (its anchor solve).
- `subtreeArrival`: the earliest feasible arrival tick in the subtree; `chosenArrival`: the arrival tick of the
  frame's chosen record, the one the earliest frame opened from it continues (the route's final arrival in the
  last frame).
- `minimumRun`: the minimum-run key (`same_face`, `step`, `slab_boost`, `landing`, `scan`) that generated the node.
Labels say what this search found useful, not what is optimal: it only explored what its heuristics generated.
"""
import glob
import gzip
import json
import sys
from pathlib import Path

INFEASIBLE_SOLVE = 'disk_control_relaxation_infeasible'


def unpack_run(report, summary):
    dfs = report['result']['searchState']['dfs']
    frames = []
    for frame in dfs['frames']:
        cont = frame['generation']['continuation']
        minimum_run = {}
        for entry in cont['minimumRunCandidates']:
            for node in entry['nodes']:
                minimum_run[node] = json.loads(entry['key'])[0]
        frames.append({
            'id': frame['id'], 'index': frame['index'], 'parent': frame['parent'], 'goal': frame['goal'],
            'guide': frame['guide'],
            'nodes': {key: {'parent': node.get('parent'), 'depth': node.get('depth'), 'status': node['status'],
                            'program': node.get('program')} for key, node in (cont.get('nodes') or {}).items()},
            'records': [{'id': record['id'], 'status': record['status'], 'arrival': record['arrival'],
                         'value': record['value'], 'ticks': record['ticks'], 'node': record['program']['decisionNode'],
                         'parent': record['program']['decisionParent'], 'program': record['program'],
                         'witness': witness_track(record)}
                        for record in frame['records']],
            'exclusions': [{'node': exclusion.get('node'), 'reason': exclusion['proof']['reason']}
                           for exclusion in cont['exclusions']],
            'decisionParents': cont.get('decisionParents') or {}, 'minimumRun': minimum_run})
    return {'ticks': summary['ticks'], 'objective': summary['objective'],
            'initial': report['result']['task']['scene']['initial'], 'frames': frames}


def witness_track(record):
    """The arrival's solved track (horizontal positions and moves per tick); None for records without a witness."""
    candidate = (record.get('witness') or {}).get('candidate')
    if candidate is None:
        return None
    return {key: candidate[key] for key in ('positions', 'velocity', 'rawMovement', 'onGround')}


def unpack(out_dir, *specs):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.profiling.trace import read_report
    for spec in specs:
        name, pattern = spec.split('=', 1)
        kept = 0
        for path in sorted(glob.glob(pattern)):
            summary = json.loads(Path(path).read_text())
            if summary.get('termination') != 'exhausted' or summary.get('ticks') is None:
                continue
            run_dir = Path(path).parent
            run = unpack_run(read_report(run_dir / 'report.json.gz'), summary)
            run['source'] = str(run_dir)
            out = Path(out_dir) / 'runs' / name / (run_key(run_dir) + '.json.gz')
            out.parent.mkdir(parents=True, exist_ok=True)
            with gzip.open(out, 'wt') as handle:
                json.dump(run, handle)
            kept += 1
        print(name, kept, 'runs', flush=True)


def run_key(run_dir):
    """The run's name: its directory, or the one above an `oracle` (batch layout) or `run` (`oracle_rerun.py`) one."""
    parts = run_dir.parts
    return parts[-2] if parts[-1] in ('oracle', 'run') else parts[-1]


def final_records(run):
    """The route's final arrivals as (frame, record) pairs: the last frame index's feasible records
    with the route's ticks and objective (equally good routes found in different frames are all final)."""
    last = max(frame['index'] for frame in run['frames'])
    finals = [(frame, record) for frame in run['frames'] if frame['index'] == last for record in frame['records']
              if record['status'] == 'feasible' and (record['arrival'], record['value']) == (run['ticks'],
                                                                                            run['objective'])]
    if not finals:
        raise ValueError(f'no final arrival with the route ticks {run["ticks"]} and objective {run["objective"]}')
    return finals


def used_records(run):
    """Per frame id: the used record ids, the chosen record id (the one the earliest frame opened from it continues,
    or the route's final arrival), and the route's record ids. Equally good routes (same ticks and objective, found
    in different frames) all count as the route."""
    by_id = {frame['id']: frame for frame in run['frames']}
    used = {frame['id']: set() for frame in run['frames']}
    chosen = {}
    for frame in sorted(run['frames'], key=lambda frame: frame['id']):
        if frame['parent'] is not None:
            used[frame['parent']['frame']].add(frame['parent']['candidate'])
            chosen.setdefault(frame['parent']['frame'], frame['parent']['candidate'])
    finals = final_records(run)
    route = {}
    for frame, record in finals:
        if frame['id'] in chosen:
            raise ValueError(f'frame {frame["id"]} has two final arrivals with the route ticks and objective')
        route.setdefault(frame['id'], set()).add(record['id'])
        used[frame['id']].add(record['id'])
        chosen[frame['id']] = record['id']
        while frame['parent'] is not None:
            route.setdefault(frame['parent']['frame'], set()).add(frame['parent']['candidate'])
            frame = by_id[frame['parent']['frame']]
    return used, chosen, route


def goal_records(run):
    """Ids of the records that reach the goal: feasible arrivals in a last-index frame, or records starting a frame
    with such a record."""
    last = max(frame['index'] for frame in run['frames'])
    starts = {}
    for frame in run['frames']:
        if frame['parent'] is not None:
            starts.setdefault(frame['parent']['candidate'], []).append(frame)
    reached = set()
    for frame in sorted(run['frames'], key=lambda frame: -frame['index']):
        for record in frame['records']:
            if frame['index'] == last and record['status'] == 'feasible' or any(
                    other['id'] in reached for child in starts.get(record['id'], []) for other in child['records']):
                reached.add(record['id'])
    return reached


def start_node(run, frame):
    """The node a frame starts from: the decision node of the record it continues, None for the first frame."""
    if frame['parent'] is None:
        return None
    parent = next(other for other in run['frames'] if other['id'] == frame['parent']['frame'])
    return next(record['node'] for record in parent['records'] if record['id'] == frame['parent']['candidate'])


def label_frame(frame, start, used, chosen, reached, route):
    nodes, records = frame['nodes'], frame['records']

    def solved_parent(key, parent):
        """The nearest solved node above, or the frame start: a candidate can be generated from a decision that was
        never solved itself, which only `decisionParents` keeps."""
        while parent not in nodes and parent != start:
            if parent not in frame['decisionParents']:
                raise ValueError(f'{key} hangs under {parent}, not under frame {frame["id"]}\'s start {start}')
            parent = frame['decisionParents'][parent]
        return parent

    parents = {key: solved_parent(key, node['parent']) for key, node in nodes.items()}
    parents.update({record['id']: solved_parent(record['id'], record['parent']) for record in records})
    children = {key: [] for key in nodes}
    for key in nodes:
        if parents[key] in nodes:
            children[parents[key]].append(key)
    infeasible = {key: 0 for key in nodes}
    screened = {key: 0 for key in nodes}
    for exclusion in frame['exclusions']:
        if exclusion['node'] in nodes:
            tally = infeasible if exclusion['reason'] == INFEASIBLE_SOLVE else screened
            tally[exclusion['node']] += 1
    hanging = {key: [] for key in nodes}
    for record in records:
        if parents[record['id']] in nodes:
            hanging[parents[record['id']]].append(record)

    def arrival(record):
        return record['arrival'] if record['status'] == 'feasible' else None

    summary = {}

    def visit(key):
        count, screens, earliest = 1 + infeasible[key] + len(hanging[key]), screened[key], None
        flags = [False, False, False]
        for record in hanging[key]:
            tick = arrival(record)
            if tick is not None and (earliest is None or tick < earliest):
                earliest = tick
            for i, ids in enumerate((used, reached, route)):
                flags[i] |= record['id'] in ids
        for child in children[key]:
            c_count, c_screens, c_earliest, c_flags = visit(child)
            count += c_count
            screens += c_screens
            if c_earliest is not None and (earliest is None or c_earliest < earliest):
                earliest = c_earliest
            flags = [a or b for a, b in zip(flags, c_flags)]
        summary[key] = (count, screens, earliest, flags)
        return summary[key]

    for key in nodes:
        if parents[key] not in nodes:
            visit(key)
    chosen_arrival = next((arrival(record) for record in records if record['id'] == chosen), None)
    rows = []
    for key, node in nodes.items():
        count, screens, earliest, (is_used, reaches, on_route) = summary[key]
        rows.append({'kind': 'node', 'id': key, 'parent': parents[key], 'depth': node['depth'],
                     'status': node['status'], 'useful': is_used, 'reachesGoal': reaches, 'onRoute': on_route,
                     'chosen': False, 'subtreeSolves': count, 'subtreeScreened': screens,
                     'subtreeArrival': earliest, 'chosenArrival': chosen_arrival,
                     'minimumRun': frame['minimumRun'].get(key)})
    for record in records:
        rows.append({'kind': 'arrival', 'id': record['id'], 'parent': parents[record['id']],
                     'depth': record['program']['decisionDepth'], 'status': record['status'],
                     'useful': record['id'] in used, 'reachesGoal': record['id'] in reached,
                     'onRoute': record['id'] in route, 'chosen': record['id'] == chosen,
                     'subtreeSolves': 1, 'subtreeScreened': 0,
                     'subtreeArrival': arrival(record), 'chosenArrival': chosen_arrival,
                     'minimumRun': frame['minimumRun'].get(record['node'])})
    return rows


def label_run(run):
    used, chosen, route = used_records(run)
    reached = goal_records(run)
    rows = []
    for frame in run['frames']:
        for row in label_frame(frame, start_node(run, frame), used[frame['id']], chosen.get(frame['id']), reached,
                               route.get(frame['id'], set())):
            rows.append({'frame': frame['id'], 'frameIndex': frame['index'], **row})
    return rows


def label(out_dir):
    out = Path(out_dir)
    with open(out / 'labels.jsonl', 'w') as handle:
        for path in sorted((out / 'runs').glob('*/*.json.gz')):
            with gzip.open(path, 'rt') as source:
                run = json.load(source)
            for row in label_run(run):
                handle.write(json.dumps({'set': path.parent.name, 'run': path.name[:-len('.json.gz')], **row}) + '\n')


if __name__ == '__main__':
    {'unpack': unpack, 'label': label}[sys.argv[1]](*sys.argv[2:])
