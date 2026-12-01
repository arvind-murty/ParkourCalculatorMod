# Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
"""Checks chain plans exactly in the horizontal plane: does a tick sequence like the chain's exist?

python research/learned-search/plan_check.py CHAIN_EVAL_JSON OUT_JSON [--faster N]

For each row of a `chain_eval.py --forced` file (with --faster N, only rows whose chain beats the solver by at least
N ticks), the chain's landings give each jump's run ticks and flight. The plan replays them with Minecraft's tick
order (friction from the ground state at tick start; sprint 45 ground and air ticks, forward-only sprint jump ticks)
and every tick's direction free, and SLSQP maximizes the smallest slack of the plan's support constraints: each
landing inside its step's tops (widened by the player's half width) and each ground tick starting on the top it runs
on. A positive slack means the plan exists horizontally. Vertical motion is taken from the chain's flights and walls
are not checked. A span starting from rest has its first tick on the ground; the chain counts that start as a
landing, so the plan is one tick shorter.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

HALF = .3


def tops(request, step):
    out = []
    for block in request['blocks']:
        if block['id'] in step:
            top = max(b[4] for b in block['boxes'])
            out += [(b[0] - HALF, b[2] - HALF, b[3] + HALF, b[5] + HALF) for b in block['boxes'] if b[4] == top]
    return out


def build(row, request):
    steps = [label.split('+') for label in row['route'].split(' ')]
    areas = [tops(request, s) for s in steps]
    rest = row['startMove'] is None
    kinds, checks, last, on = [], [], 0, 0
    first = not rest
    for step, _, _, tick, runs, *_ in row['landings']:
        flight = tick - last - runs
        start = len(kinds)
        if first or last > 0:
            kinds.append('a')  # the landing tick, in the air at its start
        ground = len(kinds)
        kinds += ['g'] * runs + ['j'] + ['a'] * (flight - 2)
        # The landing (or the start) and every run tick start on the top; the jump tick may start past its edge.
        checks += [(t, areas[on]) for t in range(start, ground + runs)]
        on = step
        last, first = tick, False
        checks.append((len(kinds), areas[on]))
    return kinds, checks


def simulate(phi, kinds, p0, m0):
    p, v, out = np.array(p0, float), np.zeros(2), [np.array(p0, float)]
    for i, (f, k) in enumerate(zip(phi, kinds)):
        d = np.array([np.cos(f), np.sin(f)])
        if i == 0 and m0 is not None:
            move, fr = np.array(m0, float), .91  # the forced landing tick's own move
        else:
            v = v + (.13 if k == 'g' else .3274 if k == 'j' else .026) * d
            move, fr = v, .546 if k in 'gj' else .91
        p = p + move
        out.append(p.copy())
        v = move * fr
    return np.array(out)


def slack(phi, kinds, checks, p0, m0):
    P = simulate(phi, kinds, p0, m0)
    worst = []
    for t, areas in checks:
        x, z = P[t]
        worst.append(max(min(x - a[0], a[2] - x, z - a[1], a[3] - z) for a in areas))
    return np.array(worst)


def check(row, request, track_start, track_move):
    """The plan's best smallest slack (positive: it exists) and its length in ticks."""
    kinds, checks = build(row, request)
    n = len(kinds)
    best = -1e9
    for seed in range(6):
        rng = np.random.default_rng(seed)
        heading = np.arctan2(row['landings'][-1][2] - track_start[1], row['landings'][-1][1] - track_start[0])
        x0 = np.append(heading + rng.normal(0, .4, n), 0.)
        cons = [{'type': 'ineq', 'fun': lambda y: slack(y[:-1], kinds, checks, track_start, track_move) - y[-1]}]
        r = minimize(lambda y: -y[-1], x0, constraints=cons, method='SLSQP', options={'maxiter': 400})
        best = max(best, float(min(slack(r.x[:-1], kinds, checks, track_start, track_move))))
    return best, n


def main(path, out_path, *flags):
    faster = int(flags[1]) if flags and flags[0] == '--faster' else None
    rows = json.loads(Path(path).read_text())['rows']
    results = []
    for row in rows:
        if 'error' in row or not row['chainReached'] or not row.get('solverLandings'):
            continue
        if faster is not None and row['solverTicks'] - row['ticks'] < faster:
            continue
        request = json.loads((Path(row['seed']) / 'map-auto.json').read_text())['request']
        best, n = check(row, request, row['startAt'], row['startMove'])
        results.append(dict(seed=row['seed'], span=row['span'], chainTicks=row['ticks'], solverTicks=row['solverTicks'],
                            planTicks=n, slack=best))
        print(row['seed'], row['span'], 'plan', n, 'ticks, slack %.4f' % best, flush=True)
    Path(out_path).write_text(json.dumps(results, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
