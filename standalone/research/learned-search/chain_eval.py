# Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
"""Checks the natural-jump chain's route ranking against the solver: for every span between automatic anchors on a
solved map, where does the block sequence of the solver's best route rank among the enumerated routes?

python research/learned-search/chain_eval.py [--forced] GUIDE_POINTS_BINARY OUT_JSON ROOT...
python research/learned-search/chain_eval.py --summarize OUT_JSON

Each ROOT/seed*/ with map-auto.json and an exhausted oracle/ solve is used. The best route is the routes.json entry
that reaches the goal with the summary's ticks and objective. Its touches are landings plus stepping cases (a grind
names its ceiling, so it is skipped). Spans run start, anchors in order, goal. The first span starts at the case's
initial position and velocity. Each later one starts anywhere on its first block at the chain's end speed of the
solver's sequence in the span before (the binary's default flat momentum when that chain does not reach); with
--forced, at the solver's own position and move on the tick it lands there (from the oracle's report, which needs
the solver's Python environment), and each row gets the solver's landings in the span for comparison.
--summarize prints the rates: rank on spans with more than one route, the solver's sequence reached, chain ticks
against the solver's, and (forced) the distance from the predicted to the solver's landing on the span's end block,
with spans whose solver route turns more than 110 degrees counted apart.
"""
import json
import math
from collections import Counter
import subprocess
import sys
from pathlib import Path


def best_route(oracle):
    summary = json.loads((oracle / 'summary.json').read_text())
    if summary.get('termination') != 'exhausted':
        return None
    for r in json.loads((oracle / 'routes.json').read_text()):
        if (r.get('recordStatus') == 'feasible' and r['solvedTicks'] == summary['ticks']
                and r['objective'] == summary['objective']):
            return r
    return None


def touches(route):
    found = route['movement']['landings'] + [c for c in route['movement']['cases']
                                             if c.get('block') and c.get('case') != 'grind']
    return [(t['tick'], t['block']) for t in sorted(found, key=lambda t: t['tick'])]


def spans(found, start, anchors, goal):
    """(start, end, block sequence, solver ticks from landing on start to landing on end) per span."""
    ticks = [0] + [t for t, _ in found]
    sequence = [start] + [b for _, b in found]
    stops = [start] + [a for a in anchors if a not in (start, goal)] + [goal]
    out, at = [], 0
    for a, b in zip(stops, stops[1:]):
        end = sequence.index(b, at)
        out.append((a, b, sequence[at:end + 1], ticks[end] - ticks[at]))
        at = end
    return out


def solver_track(oracle):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.profiling.trace import read_report
    candidate = read_report(oracle / 'report.json.gz')['result']['best']['candidate']
    return candidate['positions']


def main(*argv):
    forced = argv[0] == '--forced'
    binary, out_path, *roots = argv[1:] if forced else argv
    rows, skipped = [], []
    for root in roots:
        for seed in sorted(Path(root).glob('seed*'), key=lambda p: int(p.name[4:])):
            case, oracle = seed / 'map-auto.json', seed / 'oracle'
            if not case.exists() or not (oracle / 'summary.json').exists():
                continue
            route = best_route(oracle)
            if route is None:
                skipped.append(dict(seed=str(seed), reason='not exhausted or no best route'))
                continue
            data = json.loads(case.read_text())
            request = data['request']
            v = request['initial'].get('velocity', [0, 0, 0])
            x0, z0 = request['initial']['position'][0], request['initial']['position'][2]
            speed = math.hypot(v[0], v[2])
            found = touches(route)
            try:
                parts = spans(found, request['startBlock'], data['anchorSearch']['anchors'], request['goalBlock'])
            except ValueError:
                skipped.append(dict(seed=str(seed), reason='anchor not touched in order'))
                continue
            track = solver_track(oracle) if forced else None
            start_tick = 0
            for k, (a, b, sequence, solver_ticks) in enumerate(parts):
                command = [binary, '--input', str(case), '--from', a, '--to', b, '--rank', ','.join(sequence)]
                if k == 0:
                    command += ['--start-at', f'{x0!r},{z0!r}', '--start-velocity', f'{v[0]!r},{v[2]!r}']
                elif forced:
                    p, q = track[start_tick], track[start_tick + 1]
                    command += ['--start-at', f'{p[0]!r},{p[1]!r}',
                                '--start-velocity', f'{q[0] - p[0]!r},{q[1] - p[1]!r}']
                elif speed is not None:
                    command += ['--speed', repr(speed)]
                solver_landings = [[block, track[t][0], track[t][1], t - start_tick] for t, block in found
                                   if start_tick < t <= start_tick + solver_ticks] if forced else None
                start_tick += solver_ticks
                run = subprocess.run(command, capture_output=True, text=True)
                if run.returncode != 0:
                    rows.append(dict(seed=str(seed), span=k, start=a, end=b, sequence=sequence,
                                     error=(run.stderr.strip().splitlines() or ['failed'])[-1]))
                    speed = None
                    continue
                row = dict(seed=str(seed), span=k, start=a, end=b, sequence=sequence, solverTicks=solver_ticks,
                           startSpeed=speed, **json.loads(run.stdout))
                if forced:
                    row['solverLandings'] = solver_landings
                    row['startAt'] = track[start_tick - solver_ticks] if k else [x0, z0]
                    # The move of the landing tick the span starts on; none from rest, whose first tick is a ground tick.
                    t0 = start_tick - solver_ticks
                    row['startMove'] = ([track[t0 + 1][0] - track[t0][0], track[t0 + 1][1] - track[t0][1]] if k else
                                        None if math.hypot(v[0], v[2]) == 0 else [v[0], v[2]])
                rows.append(row)
                speed = row['speed'] if row['chainReached'] else None
            print(seed, len(parts), 'spans', flush=True)
    Path(out_path).write_text(json.dumps(dict(rows=rows, skipped=skipped), indent=1))


def summarize(path):
    data = json.loads(Path(path).read_text())
    rows = [r for r in data['rows'] if 'error' not in r]
    print(f"maps {len({r['seed'] for r in data['rows']})}, skipped {len(data['skipped'])}, "
          f"spans {len(data['rows'])}, errors {len(data['rows']) - len(rows)}")
    for name, group in (('turn <= 110', [r for r in rows if r['maxTurn'] <= 110]),
                        ('turn > 110', [r for r in rows if r['maxTurn'] > 110])):
        multi = [r for r in group if r['count'] > 1 and r['rank'] is not None]
        reached = [r for r in group if r['chainReached']]
        print(f"{name}: spans {len(group)}, solver sequence reached {len(reached)}, spans with several routes "
              f"{len(multi)}: rank 1 {sum(r['rank'] == 1 for r in multi)}, top 5 {sum(r['rank'] <= 5 for r in multi)}")
        diffs = Counter(r['ticks'] - r['solverTicks'] for r in reached)
        print(f"  chain - solver ticks: exact {diffs[0]}, faster {sum(v for k, v in diffs.items() if k < 0)}, "
              f"slower {sum(v for k, v in diffs.items() if k > 0)}: {sorted(diffs.items())}")
        # Along the solver's last jump as well: either side of a straight path is the same landing for progress.
        ends, along = [], []
        for r in reached:
            if not r.get('solverLandings') or not r['landings']:
                continue
            (px, pz), (sx, sz) = r['landings'][-1][1:3], r['solverLandings'][-1][1:3]
            ox, oz = r['solverLandings'][-2][1:3] if len(r['solverLandings']) > 1 else r['startAt']
            ux, uz, ul = sx - ox, sz - oz, math.hypot(sx - ox, sz - oz)
            ends.append(math.hypot(px - sx, pz - sz))
            along.append(abs((px - sx) * ux + (pz - sz) * uz) / ul if ul > 1e-9 else ends[-1])
        for label, values in (('end landing distance', ends), ('  along the last jump', along)):
            if values:
                values.sort()
                print(f"  {label}: median {values[len(values) // 2]:.3f}, within 0.25 "
                      f"{sum(e <= .25 for e in values)}/{len(values)}, within 0.5 {sum(e <= .5 for e in values)}/{len(values)}")


if __name__ == '__main__':
    if sys.argv[1] == '--summarize':
        summarize(sys.argv[2])
    else:
        main(*sys.argv[1:])
