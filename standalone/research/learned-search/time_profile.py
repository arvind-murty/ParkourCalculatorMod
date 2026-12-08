# Unverified, potentially useful: not in the current flow and not audited; verify before profiling again (README "Legacy").
"""Where the search's time goes, from the timers a run already saves (no rerun, no profiler overhead).

python research/learned-search/time_profile.py collect LABEL_DIR
python research/learned-search/time_profile.py summarize LABEL_DIR

`collect` reads the report of every run `labels.py unpack` kept and writes `LABEL_DIR/time/<set>/<run>.json`
(runs already written are skipped). The DFS stamps each transition with its elapsed search seconds, so the
interval before a transition belongs to the step that transition ends:
- `generated_batch`: generation (move enumeration, screens, and the node solves run while enumerating);
- after a `dispatch`: an anchor arrival's solve (it ends at `scored`, or at `hard_jump_latched` when the arrival
  latches its jump);
- `frame_end_confirmed` / `frame_end_rejected`: the full-strength re-solve of a frame's chosen arrival;
- anything else: DFS bookkeeping; before the first transition: setup; after the last: finalization.
Each node solve records its own elapsed seconds (`observations.decisions[*].queries`, taken around preparation and
the solve in `native/cpp/src/search/dfs.cpp`), so generation minus node solves is enumeration plus screens.
`requests.json`, where the run kept one, splits solver requests by kind.

`summarize` prints the shares per set and the seconds per expansion and per node solve.
"""
import collections
import glob
import gzip
import json
import sys
from pathlib import Path

INFEASIBLE_SOLVE = 'disk_control_relaxation_infeasible'
STEP = {'generated_batch': 'generation', 'frame_end_confirmed': 'frameEnd',
        'frame_end_rejected': 'frameEnd'}


def run_times(report, requests):
    result = report['result']
    dfs = result['searchState']['dfs']
    steps = collections.Counter()
    kinds = collections.Counter()
    frame_generation = collections.Counter()
    previous = 0.
    sessions = {t['session'] for t in dfs['transitions']}
    for index, transition in enumerate(dfs['transitions']):
        seconds = transition['elapsedSeconds'] - previous
        previous = transition['elapsedSeconds']
        after = dfs['transitions'][index - 1]['kind'] if index else None
        step = ('setup' if after is None else 'arrival' if after == 'dispatch'
                else STEP.get(transition['kind'], 'bookkeeping'))
        steps[step] += seconds
        kinds[f"{after}>{transition['kind']}"] += seconds
        if step == 'generation':
            frame_generation[transition['frame']] += seconds
    steps['finalization'] += result['elapsedSeconds'] - previous
    frame_of = {key: frame['id'] for frame in dfs['frames'] for key in frame['generation']['continuation']['nodes']}
    nodes = collections.Counter()
    node_seconds = collections.Counter()
    frame_nodes = collections.Counter()
    node_elapsed = []
    for key, decision in dfs['observations']['decisions'].items():
        for query in decision.get('queries', []):
            nodes[query['status']] += 1
            node_seconds[query['status']] += query['elapsedSeconds']
            node_elapsed.append(query['elapsedSeconds'])
            if key in frame_of:
                frame_nodes[frame_of[key]] += query['elapsedSeconds']
    exclusions = collections.Counter(
        'infeasible' if e['proof']['reason'] == INFEASIBLE_SOLVE else 'screened'
        for frame in dfs['frames'] for e in frame['generation']['continuation']['exclusions'])
    by_kind = collections.defaultdict(lambda: [0, 0.])
    for row in requests or []:
        kind = ('frameEnd' if row.get('frameEnd') else 'confirmation' if row.get('confirmation')
                else 'fullStrength' if row.get('backend') == 'ipopt' else 'relaxed')
        by_kind[kind][0] += 1
        by_kind[kind][1] += row.get('seconds') or 0.
    return {'searchSeconds': result['elapsedSeconds'], 'expanded': dfs['expanded'], 'sessions': len(sessions),
            'steps': dict(steps), 'kinds': dict(kinds), 'nodes': dict(nodes), 'nodeSeconds': dict(node_seconds),
            'nodeElapsed': sorted(node_elapsed, reverse=True),
            'records': sum(len(frame['records']) for frame in dfs['frames']), 'exclusions': dict(exclusions),
            'work': result['work'], 'requests': dict(by_kind) if requests is not None else None,
            'frames': [{'id': frame_id, 'generation': seconds, 'nodes': frame_nodes.get(frame_id, 0.)}
                       for frame_id, seconds in sorted(frame_generation.items())]}


def collect(label_dir):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.profiling.trace import read_report
    out = Path(label_dir)
    for path in sorted((out / 'runs').glob('*/*.json.gz')):
        target = out / 'time' / path.parent.name / (path.name[:-len('.json.gz')] + '.json')
        if target.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            source = Path(json.load(handle)['source'])
        requests_path = source / 'requests.json'
        requests = json.loads(requests_path.read_text()) if requests_path.exists() else None
        times = run_times(read_report(source / 'report.json.gz'), requests)
        times['source'] = str(source)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(times))
        print(target, round(times['searchSeconds'], 2), flush=True)


def summarize(label_dir):
    families = collections.defaultdict(list)
    for path in sorted(glob.glob(str(Path(label_dir) / 'time' / '*' / '*.json'))):
        name = Path(path).parent.name
        families[family(name)].append(json.loads(Path(path).read_text()))
    families['all'] = [run for runs in list(families.values()) for run in runs]
    for name, runs in families.items():
        total = sum(run['searchSeconds'] for run in runs)
        steps = collections.Counter()
        for run in runs:
            steps.update(run['steps'])
        kinds = collections.Counter()
        for run in runs:
            kinds.update(run['kinds'])
        node_seconds = sum(sum(run['nodeSeconds'].values()) for run in runs)
        node_count = sum(sum(run['nodes'].values()) for run in runs)
        expanded = sum(run['expanded'] for run in runs)
        enumeration = steps['generation'] - node_seconds
        print(f'== {name}: {len(runs)} runs, {total:.1f} s search, {expanded} expansions, {node_count} node solves')
        for step in ('setup', 'generation', 'arrival', 'frameEnd', 'bookkeeping', 'finalization'):
            print(f'  {step:13s} {steps[step]:9.2f} s {100 * steps[step] / total:5.1f}%')
        other = {kind: s for kind, s in kinds.items()
                 if not kind.startswith(('None>', 'dispatch>')) and kind.split('>')[1] not in STEP}
        print('  bookkeeping by transition: ' + ', '.join(f'{kind} {s:.2f}' for kind, s in
                                                          sorted(other.items(), key=lambda kv: -kv[1])))
        print(f'  generation = node solves {node_seconds:.2f} s ({100 * node_seconds / total:.1f}%)'
              f' + enumeration and screens {enumeration:.2f} s ({100 * enumeration / total:.1f}%)')
        print(f'  per expansion: enumeration and screens {1000 * enumeration / max(expanded, 1):.1f} ms;'
              f' per node solve {1000 * node_seconds / max(node_count, 1):.1f} ms')


def family(name):
    return 'ip' if name == 'ip' else 'p2' if name.startswith('p2') else 'random' if name.startswith('p3b') else 'p3'


if __name__ == '__main__':
    {'collect': collect, 'summarize': summarize}[sys.argv[1]](*sys.argv[2:])
