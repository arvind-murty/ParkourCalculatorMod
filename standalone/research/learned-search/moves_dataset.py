"""The per-move dataset of the labelled runs (`frame_facts moves`): every move offered at each decision state.

python research/learned-search/moves_dataset.py collect LABEL_DIR OUT_DIR
python research/learned-search/moves_dataset.py summarize LABEL_DIR OUT_DIR

`collect` runs `frame_facts moves` on the report of every run unpacked in LABEL_DIR (`labels.py unpack`) and writes
`OUT_DIR/<set>/<run>.jsonl`: per decision state on the way to each feasible anchor arrival, every move the core's
generators build there (unscreened) and, per move taken, the arrivals that took it.

`summarize` joins each taken move with its arrivals' labels (`labels.py label`: `onRoute`, `useful`) and prints how
many states give a real choice: more than one move offered and a move taken toward a useful arrival.
"""
import collections
import gzip
import json
import statistics
import subprocess
import sys
from pathlib import Path

STANDALONE = Path(__file__).resolve().parents[2]
FRAME_FACTS = STANDALONE / 'build' / 'learned-search' / 'frame_facts'


def collect(label_dir, out_dir):
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        out = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'rt') as handle:
            source = STANDALONE / json.load(handle)['source']
        done = subprocess.run([str(FRAME_FACTS), 'moves', str(source / 'report.json.gz'), str(out) + '.part'],
                              capture_output=True, text=True)
        print(path.parent.name, path.name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1], flush=True)
        if done.returncode == 0:
            Path(str(out) + '.part').rename(out)


def arrival_labels(label_dir):
    """(set, run, record id) -> the arrival row's labels."""
    out = {}
    with open(Path(label_dir) / 'dataset.jsonl') as handle:
        for line in handle:
            row = json.loads(line)
            if row['kind'] == 'arrival':
                out[(row['set'], row['run'], row['id'])] = row
    return out


def summarize(label_dir, out_dir):
    labels = arrival_labels(label_dir)
    counts = collections.Counter()
    offered = []
    for path in sorted(Path(out_dir).glob('*/*.jsonl')):
        run_set, run = path.parent.name, path.stem
        with open(path) as handle:
            for line in handle:
                state = json.loads(line)
                counts['states'] += 1
                offered.append(len(state['moves']))
                kinds = set()
                for taken in state['taken']:
                    rows = [labels.get((run_set, run, record)) for record in taken['records']]
                    rows = [row for row in rows if row]
                    if any(row['onRoute'] for row in rows):
                        kinds.add('onRoute')
                    if any(row['useful'] for row in rows):
                        kinds.add('useful')
                choice = len(state['moves']) > 1
                counts['with a choice'] += choice
                counts['with a choice, a move toward a useful arrival'] += choice and 'useful' in kinds
                counts['with a choice, a move on the route'] += choice and 'onRoute' in kinds
                counts['more than one move taken'] += len(state['taken']) > 1
    for key, value in counts.items():
        print(f'{key}: {value}')
    if offered:
        print('moves offered per state: median', statistics.median(offered), 'max', max(offered))


if __name__ == '__main__':
    {'collect': collect, 'summarize': summarize}[sys.argv[1]](*sys.argv[2:])
