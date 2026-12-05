"""Natural jumps of the moves offered along the labelled runs' arrivals (`frame_facts natural`).

python research/learned-search/natural_jumps.py collect LABEL_DIR OUT_DIR
python research/learned-search/natural_jumps.py finals LABEL_FILE
python research/learned-search/natural_jumps.py summarize LABEL_DIR OUT_DIR [contact]

`collect` runs `frame_facts natural` on the report of every run unpacked in LABEL_DIR (`labels.py unpack`), with the
run's final arrivals (`finals` prints them for one label file), and writes `OUT_DIR/<set>/<run>.jsonl`: per arrival
and decision state, every move offered there with the search's screen reason and, for a jump, its natural jump toward
the frame's anchor guide point and (`contact`) toward the route's first contact guide point after the jump's landing
(for arrivals off the route, the arrival's own). `summarize ... contact` scores the second.

`summarize` reads the states of the arrivals on each run's route (`labels.used_records`). Offered jumps are the jump
moves the search's screen passes. Where the arrival jumps, it ranks the taken jump against every other offered jump
by each score on its own (fit higher being better; distance and airtime lower), counting ties as the taken jump's own
rank; the scores are weightings a model combines, so none is a gate for the others. Where the arrival runs a tick,
it compares the best fit offered there with the fit of the jump the route takes next.
"""
import collections
import gzip
import json
import subprocess
import sys
from pathlib import Path

from labels import final_records, used_records

STANDALONE = Path(__file__).resolve().parents[2]
FRAME_FACTS = STANDALONE / 'build/learned-search/frame_facts'
SCORES = ('fit', 'distance', 'airtime')


def final_ids(run):
    return [record['id'] for _, record in final_records(run)]


def finals(label_file):
    with gzip.open(label_file, 'rt') as handle:
        print(' '.join(final_ids(json.load(handle))))


def collect(label_dir, out_dir):
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        out = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        done = subprocess.run([str(FRAME_FACTS), 'natural', str(STANDALONE / run['source'] / 'report.json.gz'),
                               str(out) + '.part', *final_ids(run)], capture_output=True, text=True)
        print(path.parent.name, path.name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1], flush=True)
        if done.returncode == 0:
            Path(str(out) + '.part').rename(out)


def score(move, name):
    """The score, lower being better (fit is higher-better, so negated)."""
    if name == 'airtime':
        return move['airtime']
    return -move['natural']['fit'] if name == 'fit' else move['natural'][name]


def summarize(label_dir, out_dir, target='natural'):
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
        by_record = collections.defaultdict(list)
        for line in facts.read_text().splitlines():
            state = json.loads(line)
            for move in state['moves']:
                if move['natural'] is not None:
                    move['natural'] = move[target]
            if state['record'] in route_ids and state['taken']:
                by_record[state['record']].append(state)
        for states in by_record.values():
            states.sort(key=lambda state: state['tick'])
            for i, state in enumerate(states):
                totals['states'] += 1
                moves = state['moves']
                taken = moves[state['taken'][0]]
                offered = [m for m in moves if m['natural'] is not None and m['screen'] is None]
                if taken['natural'] is None:
                    totals['run states'] += 1
                    later = next((s['moves'][s['taken'][0]] for s in states[i + 1:]
                                  if s['moves'][s['taken'][0]]['natural'] is not None), None)
                    if offered and later is not None:
                        totals['run states with an offered jump and a later route jump'] += 1
                        totals['  ...the later route jump fits at least as well as every jump offered now'] += (
                            later['natural']['fit'] >= max(m['natural']['fit'] for m in offered))
                    continue
                totals['jump states'] += 1
                if 'targetKind' in taken['natural']:
                    kind = taken['natural']['targetKind']
                    totals[f'taken target: {kind}'] += 1
                    if kind == 'beyond' and state['tick'] + taken['airtime'] != run['ticks']:
                        totals['taken target: beyond, not the route\'s last jump'] += 1
                fit = taken['natural']['fit']
                totals['taken fit: 1' if fit == 1 else 'taken fit: 0.9 to 1' if fit >= .9 else
                       'taken fit: 0.7 to 0.9' if fit >= .7 else 'taken fit: 0.4 to 0.7' if fit >= .4 else
                       'taken fit: below 0.4'] += 1
                others = [m for m in offered if m is not taken]
                if not others:
                    totals['jump states with no other offered jump'] += 1
                    continue
                totals['jump states with alternatives'] += 1
                for name in SCORES:
                    better = sum(score(m, name) < score(taken, name) for m in others)
                    totals[f'{name}: taken best'] += better == 0
                    totals[f'{name}: others beating taken'] += better
                totals['others offered'] += len(others)
    for key in sorted(totals):
        print(f'{key}: {totals[key]}')


if __name__ == '__main__':
    {'collect': collect, 'finals': finals, 'summarize': summarize}[sys.argv[1]](*sys.argv[2:])
