"""Natural jumps of the moves offered along the labelled runs' arrivals (`frame_facts natural`).

python research/learned-search/natural_jumps.py collect LABEL_DIR OUT_DIR
python research/learned-search/natural_jumps.py summarize LABEL_DIR OUT_DIR

`collect` runs `frame_facts natural` on the report of every run unpacked in LABEL_DIR (`labels.py unpack`) and writes
`OUT_DIR/<set>/<run>.jsonl`: per arrival and decision state, every move offered there with the search's screen
reason and, for a jump, its natural jump toward the frame's anchor guide point.

`summarize` reads the states of the arrivals on each run's route (`labels.used_records`). Offered jumps are the jump
moves the search's screen passes. Where the arrival jumps, it ranks the taken jump among the offered ones by each
score among the jumps that fit exactly when it does (fit higher being better; miss, distance and airtime lower),
counting ties as the taken jump's own rank. Where the arrival runs a tick, it counts the states where some offered jump already fits.
"""
import collections
import gzip
import json
import subprocess
import sys
from pathlib import Path

from labels import used_records

STANDALONE = Path(__file__).resolve().parents[2]
FRAME_FACTS = STANDALONE / 'build/learned-search/frame_facts'
SCORES = ('fit', 'miss', 'distance', 'airtime')


def collect(label_dir, out_dir):
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        out = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'rt') as handle:
            source = STANDALONE / json.load(handle)['source']
        done = subprocess.run([str(FRAME_FACTS), 'natural', str(source / 'report.json.gz'), str(out) + '.part'],
                              capture_output=True, text=True)
        print(path.parent.name, path.name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1], flush=True)
        if done.returncode == 0:
            Path(str(out) + '.part').rename(out)


def score(move, name):
    """The score, lower being better (fit is higher-better, so negated)."""
    if name == 'airtime':
        return move['airtime']
    return -move['natural']['fit'] if name == 'fit' else move['natural'][name]


def summarize(label_dir, out_dir):
    totals = collections.Counter()
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        facts = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if not facts.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        _, _, route = used_records(run)
        route_ids = {record for records in route.values() for record in records}
        totals['runs'] += 1
        for line in facts.read_text().splitlines():
            state = json.loads(line)
            if state['record'] not in route_ids or not state['taken']:
                continue
            totals['states'] += 1
            moves = state['moves']
            taken = moves[state['taken'][0]]
            offered = [m for m in moves if m['natural'] is not None and m['screen'] is None]
            if taken['natural'] is None:
                totals['run states'] += 1
                totals['run states where an offered jump fits'] += any(m['natural']['fits'] for m in offered)
                continue
            totals['jump states'] += 1
            totals['taken jump fits'] += taken['natural']['fits']
            others = [m for m in offered if m is not taken]
            if not others:
                totals['jump states with no other offered jump'] += 1
                continue
            totals['jump states with alternatives'] += 1
            totals['others offered'] += len(others)
            totals['others that fit'] += sum(m['natural']['fits'] for m in others)
            fitting = [m for m in others if m['natural']['fits']]
            if taken['natural']['fits']:
                totals['taken fits; fitting others'] += len(fitting)
            for name in SCORES:
                # Ranked against the others that fit as well as it does (fit first).
                peers = [m for m in others if m['natural']['fits'] == taken['natural']['fits']]
                better = sum(score(m, name) < score(taken, name) for m in peers)
                totals[f'{name}: taken best among equally fitting'] += better == 0
                totals[f'{name}: peers beating taken'] += better
                totals[f'{name}: peers'] += len(peers)
    for key in sorted(totals):
        print(f'{key}: {totals[key]}')


if __name__ == '__main__':
    {'collect': collect, 'summarize': summarize}[sys.argv[1]](*sys.argv[2:])
