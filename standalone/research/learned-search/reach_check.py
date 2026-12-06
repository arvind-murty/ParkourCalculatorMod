"""Checks the automatic-anchor jump graph against solved routes: every feasible route the solver found must move
between landing blocks only along graph edges, or the reach bound is unsound.

python research/learned-search/reach_check.py AUTO_ANCHORS_BINARY OUT_JSON ROOT...

Each solve directory under a ROOT that holds routes.json is checked against its case: the sibling NAME.json of
directory NAME, or map-auto.json beside an oracle/ directory. The graph comes from `auto_anchors --plan`.
"""
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path


def case_of(solve):
    sibling = solve.with_suffix('.json')
    if sibling.exists():
        return sibling
    if solve.name == 'oracle' and (solve.parent / 'map-auto.json').exists():
        return solve.parent / 'map-auto.json'
    return None


def plan_of(binary, case, cache, scratch):
    request = json.loads(case.read_text())['request']
    key = hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest()
    if key not in cache:
        out, plan = Path(scratch) / 'case.json', Path(scratch) / 'plan.json'
        run = subprocess.run([binary, '--input', str(case), '--output', str(out), '--plan', str(plan)],
                             capture_output=True, text=True)
        if run.returncode != 0:
            cache[key] = dict(error=run.stderr.strip().splitlines()[-1] if run.stderr.strip() else 'failed')
        else:
            p = json.loads(plan.read_text())
            node = {b: n['node'] for n in p['nodes'] for b in n['node'].split('+')}
            edges = {(e['from'], e['to']): e for e in p['edges']}
            cache[key] = dict(node=node, edges=edges)
    return cache[key]


def main(binary, out_path, *roots):
    cache, cases, routes, steps, violations, errors = {}, 0, 0, 0, [], []
    with tempfile.TemporaryDirectory() as scratch:
        for root in roots:
            for found in sorted(Path(root).rglob('routes.json')):
                solve = found.parent
                case = case_of(solve)
                if case is None:
                    continue
                plan = plan_of(binary, case, cache, scratch)
                if 'error' in plan:
                    errors.append(dict(solve=str(solve), error=plan['error']))
                    continue
                cases += 1
                for r in json.loads(found.read_text()):
                    if r.get('recordStatus') != 'feasible':
                        continue
                    routes += 1
                    path = []
                    # Stepping cases (blips, slab boosts) put the player on their face without a landing entry; a
                    # grind names its ceiling instead. A top face is named by its blocks ("b4+b5"), each in one node.
                    touches = r['movement']['landings'] + [c for c in r['movement']['cases']
                                                           if c.get('face') and c.get('case') != 'grind']
                    for landing in sorted(touches, key=lambda t: t['tick']):
                        n = plan['node'].get(landing['face'].split(' ')[0].split('+')[0])
                        if n is not None and (not path or path[-1] != n):
                            path.append(n)
                    for a, b in zip(path, path[1:]):
                        steps += 1
                        if (a, b) not in plan['edges']:
                            violations.append(dict(solve=str(solve), frame=r.get('frame'), node=r.get('node'),
                                                   step=[a, b]))
    summary = dict(cases=cases, routes=routes, steps=steps, violations=len(violations), planErrors=len(errors))
    Path(out_path).write_text(json.dumps(dict(summary=summary, violations=violations, errors=errors), indent=1))
    print(json.dumps(summary))


if __name__ == '__main__':
    main(*sys.argv[1:])
