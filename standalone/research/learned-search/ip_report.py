"""Summarizes an ip_batch.sh run: map outcomes, hop acceptance per (distance, height), and the oracle table."""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path


def main(out):
    out = Path(out)
    maps = sorted((p for p in out.glob('seed*') if p.is_dir()), key=lambda p: int(p.name[4:]))
    status, hops, rows = Counter(), defaultdict(Counter), []
    for m in maps:
        case = json.loads((m / 'map.json').read_text())
        prov = case['provenance']
        status[prov['status']] += 1
        witness_ticks = None
        for line in (m / 'proposals.jsonl').read_text().splitlines():
            p = json.loads(line)
            hops[(p['hop']['distance'], p['hop']['height'])][p['outcome']] += 1
            if p['outcome'] == 'accepted':
                witness_ticks = p['ticks']
        summary_path = m / 'oracle' / 'summary.json'
        s = json.loads(summary_path.read_text()) if summary_path.exists() else None
        rows.append([m.name, prov['status'], len(case['request']['blocks']), witness_ticks,
                     s and s['termination'], s and s['ticks'],
                     s['ticks'] - witness_ticks if s and s['ticks'] is not None and witness_ticks is not None else None,
                     s and s['work']['solverCalls'], s and s['expandedPrefixes'],
                     s and round(s['searchSeconds'], 2), s and s.get('allReplaysPassed', all(v['passed'] for v in s.get('validation') or []))])

    lines = [f'# IP tier batch: {out}', '', f'{len(maps)} maps: ' + ', '.join(f'{k} {v}' for k, v in sorted(status.items())), '',
             '## Hop proposals per (distance, height)', '',
             '| distance | height | proposed | accepted | rejected | collision | solver_error | acceptance |', '|' + '---|' * 8]
    for (d, h), c in sorted(hops.items()):
        total = sum(c.values())
        lines.append(f"| {d} | {h} | {total} | {c['accepted']} | {c['rejected']} | {c['collision']} | {c['solver_error']} | "
                     f"{c['accepted'] / total:.2f} |")
    lines += ['', '## Unanchored oracle', '',
              '| map | status | blocks | witness ticks | termination | ticks | ticks - witness | solverCalls | expandedPrefixes | searchSeconds | allReplaysPassed |',
              '|' + '---|' * 11]
    lines += ['| ' + ' | '.join('-' if v is None else str(v) for v in r) + ' |' for r in rows]
    (out / 'report.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main(sys.argv[1])
