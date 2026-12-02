"""Guide points read off the solves of the labelled runs (`frame_facts tight`).

python research/learned-search/tight_points.py collect LABEL_DIR OUT_DIR
python research/learned-search/tight_points.py summarize LABEL_DIR OUT_DIR

`collect` runs `frame_facts tight` on the report of every run unpacked in LABEL_DIR (`labels.py unpack`) and writes
`OUT_DIR/<set>/<run>.jsonl`: per feasible record, whether its rebuilt problem reproduces the witness positions, its
guide points before solving (every X or Z row as the block face it bounds) and the tight ones.

`summarize` prints, over all records and over the chosen arrival of each frame (`labels.used_records`): the
reproduction rate, guide points before solving and tight ones by kind, the names of tight rows left unmapped, how
often a take-off binds its block's forward edge, and how many tight corners each obstacle pass (a jump past an
obstacle face) has. A take-off is the
last ground contact tick before an airborne tick; its forward edge is the bound of its block's region on the axis
and side the next landing lies along (the larger displacement axis).
"""
import bisect
import collections
import gzip
import json
import subprocess
import sys
from pathlib import Path

from labels import used_records

STANDALONE = Path(__file__).resolve().parents[2]
FRAME_FACTS = STANDALONE / 'build/learned-search/frame_facts'


def collect(label_dir, out_dir):
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        out = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'rt') as handle:
            source = STANDALONE / json.load(handle)['source']
        done = subprocess.run([str(FRAME_FACTS), 'tight', str(source / 'report.json.gz'), str(out) + '.part'],
                              capture_output=True, text=True)
        print(path.parent.name, path.name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1], flush=True)
        if done.returncode == 0:
            Path(str(out) + '.part').rename(out)


def takeoffs(record):
    """(tick, axis, side) of each take-off: the last ground contact tick before an airborne tick, toward the next
    ground contact's position."""
    ground = sorted({contact['tick'] for contact in record['ground']})
    positions = record['positions']
    out = []
    for here, after in zip(ground, ground[1:]):
        if after == here + 1:
            continue
        dx = positions[after][0] - positions[here][0]
        dz = positions[after][1] - positions[here][1]
        axis = 'X' if abs(dx) >= abs(dz) else 'Z'
        side = 'hi' if (dx if axis == 'X' else dz) > 0 else 'lo'
        out.append((here, axis, side))
    return out


def corners_by_jump(record):
    """{(jump, blocks): tight corners}: obstacle corners grouped by the jump that passes them, the jump being the
    flight that ends at the next ground contact."""
    ground = sorted({contact['tick'] for contact in record['ground']})
    out = collections.defaultdict(set)
    for point in record['tightPoints']:
        if point['kind'] == 'obstacle':
            key = (bisect.bisect_left(ground, point['tick']), '+'.join(point['blocks']))
            out[key].update(tuple(corner) for corner in point['corners'])
    return out


def forward_edge_bound(record, tick, axis, side):
    return any(p['tick'] == tick and p['kind'] == 'support' and p['axis'] == axis and p['side'] == side
               for p in record['tightPoints'])


def summarize(label_dir, out_dir):
    totals = {scope: collections.Counter() for scope in ('all', 'chosen')}
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        facts = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if not facts.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        _, chosen, _ = used_records(run)
        chosen_ids = set(chosen.values())
        for line in facts.read_text().splitlines():
            record = json.loads(line)
            for scope in ('all', 'chosen'):
                if scope == 'chosen' and record['record'] not in chosen_ids:
                    continue
                t = totals[scope]
                t['records'] += 1
                t['reproduced'] += record['reproduced']
                for point in record.get('guidePoints', []):
                    t['rows'] += 1
                    t['row kind ' + point['kind']] += 1
                for point in record.get('tightPoints', []):
                    t['points'] += 1
                    t['kind ' + point['kind']] += 1
                    if point['kind'] == 'unmapped':
                        t['unmapped ' + (point['name'] or '').split(':')[0]] += 1
                for corners in corners_by_jump(record).values() if 'tightPoints' in record else []:
                    t['obstacle passes'] += 1
                    t[f'passes with {min(len(corners), 2)} tight corners'] += 1
                for tick, axis, side in takeoffs(record) if 'tightPoints' in record else []:
                    t['takeoffs'] += 1
                    t['forward edge bound'] += forward_edge_bound(record, tick, axis, side)
    for scope, t in totals.items():
        print(f'== {scope}: {t["records"]} records, {t["reproduced"]} reproduced exactly; {t["rows"]} guide points '
              f'before solving ({", ".join(f"{k[9:]} {v}" for k, v in sorted(t.items()) if k.startswith("row kind "))}); '
              f'{t["points"]} tight ({", ".join(f"{k[5:]} {v}" for k, v in sorted(t.items()) if k.startswith("kind "))}); '
              f'tight unmapped by name ({", ".join(f"{k[9:]} {v}" for k, v in sorted(t.items()) if k.startswith("unmapped "))}); '
              f'{t["takeoffs"]} take-offs, {t["forward edge bound"]} with the forward edge tight; '
              f'{t["obstacle passes"]} obstacle passes (jump and face), with 0/1/2+ tight corners: '
              f'{t["passes with 0 tight corners"]}/{t["passes with 1 tight corners"]}/{t["passes with 2 tight corners"]}')


if __name__ == '__main__':
    {'collect': collect, 'summarize': summarize}[sys.argv[1]](*sys.argv[2:])
