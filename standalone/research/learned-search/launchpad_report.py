"""Summarizes a launchpad_batch.sh run: map outcomes, hops per template (placed, technique used, monotone bisection)
and the auto-anchored oracle against each map's witness."""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path


def summary(path):
    return json.loads(path.read_text()) if path.exists() else None


def main(out):
    out = Path(out)
    maps = sorted((p for p in out.glob('seed*') if p.is_dir()), key=lambda p: int(p.name[4:]))
    status, templates, rows = Counter(), defaultdict(Counter), []
    for m in maps:
        for line in (m / 'proposals.jsonl').read_text().splitlines():
            hop = json.loads(line)
            t = templates[hop['spec']['technique']]
            t['proposed'] += 1
            t[hop['outcome']] += 1
            probes = hop.get('probes', [])
            t['probes'] += len(probes)
            t['probeTimeouts'] += sum(p.get('termination') == 'deadline' for p in probes)
            t['solverErrors'] += sum(p.get('outcome') == 'solver_error' for p in probes)
            t['nonMonotone'] += bool(hop.get('nonMonotone'))
            if hop['outcome'] == 'placed':
                t['techniqueFallback'] += hop.get('techniqueFallback', -1) >= 0
        if not (m / 'map.json').exists():
            status['no map'] += 1
            rows.append([m.name, 'no map'] + [None] * 9)
            continue
        case = json.loads((m / 'map.json').read_text())
        prov = case['provenance']
        status[prov['status']] += 1
        witness = summary(m / prov['witness'] / 'summary.json')
        auto = json.loads((m / 'map-auto.json').read_text()) if (m / 'map-auto.json').exists() else None
        s = summary(m / 'oracle' / 'summary.json')
        w = witness and witness['ticks']
        rows.append([m.name, prov['status'], len(prov['hops']), ' '.join(h['spec']['technique'] for h in prov['hops']), w,
                     auto and (' '.join(auto['anchorSearch']['anchors']) or '-'), s and s['termination'], s and s['ticks'],
                     s['ticks'] - w if s and s['ticks'] is not None and w is not None else None,
                     s and s['work']['solverCalls'], s and round(s['searchSeconds'], 2)])

    lines = [f'# Launchpad tier batch: {out}', '', f'{len(maps)} seeds: ' + ', '.join(f'{k} {v}' for k, v in sorted(status.items())),
             '', '## Hops per template', '',
             '| template | proposed | placed | redrawn | technique unused | placed by fallback | probes | probe deadlines | '
             'solver errors | non-monotone |', '|' + '---|' * 10]
    for name, c in sorted(templates.items()):
        lines.append(f"| {name} | {c['proposed']} | {c['placed']} | {c['redrawn']} | {c['technique_unused']} | "
                     f"{c['techniqueFallback']} | {c['probes']} | {c['probeTimeouts']} | {c['solverErrors']} | {c['nonMonotone']} |")
    lines += ['', '## Auto-anchored oracle', '',
              '| map | status | hops | templates | witness ticks | auto anchors | termination | ticks | ticks - witness | '
              'solverCalls | searchSeconds |', '|' + '---|' * 11]
    lines += ['| ' + ' | '.join('-' if v is None else str(v) for v in r) + ' |' for r in rows]
    (out / 'report.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main(sys.argv[1])
