"""Rerun the labelled oracle runs on the current solver with search records, in work-only mode.

python research/learned-search/oracle_rerun.py run LABEL_DIR OUT_DIR [RUN...]
python research/learned-search/oracle_rerun.py compare LABEL_DIR OUT_DIR

`run` takes every run unpacked in LABEL_DIR (`labels.py unpack`), finds the case it was solved from (its provenance
command's `--input`), writes a copy with `work_only: true` (so the outcome does not depend on machine load) to
`OUT_DIR/<set>/<run>/case.json` and solves it with `tools.profiling.run --records` into the same directory. RUN
limits the rerun to `<set>/<run>` names. A directory with a `summary.json` is skipped, so the batch resumes.

`compare` prints, per set, how many reruns ended `exhausted` and how many found a route of the same ticks as the
original run; the original 467-run dataset stays the reference.
"""
import collections
import gzip
import json
import subprocess
import sys
from pathlib import Path

STANDALONE = Path(__file__).resolve().parents[2]


def originals(label_dir):
    """(set, run) -> the original run's directory, in name order."""
    out = {}
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        with gzip.open(path, 'rt') as handle:
            out[(path.parent.name, path.name[:-len('.json.gz')])] = STANDALONE / json.load(handle)['source']
    return out


def case_of(source):
    command = json.loads((source / 'provenance.json').read_text())['command']
    return STANDALONE / command[command.index('--input') + 1]


def run(label_dir, out_dir, *names):
    for (run_set, name), source in originals(label_dir).items():
        if names and f'{run_set}/{name}' not in names:
            continue
        out = Path(out_dir) / run_set / name
        if (out / 'summary.json').exists():
            continue
        out.mkdir(parents=True, exist_ok=True)
        case = json.loads(case_of(source).read_text())
        case['settings']['work_only'] = True
        (out / 'case.json').write_text(json.dumps(case))
        done = subprocess.run([sys.executable, '-m', 'tools.profiling.run', '--input', str(out / 'case.json'),
                               '--output', str(out / 'run'), '--records'],
                              cwd=STANDALONE, capture_output=True, text=True)
        if done.returncode == 0 and (out / 'run' / 'summary.json').exists():
            (out / 'summary.json').write_text((out / 'run' / 'summary.json').read_text())
        print(run_set, name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1][:200], flush=True)


def compare(label_dir, out_dir):
    counts = collections.defaultdict(collections.Counter)
    for (run_set, name), source in originals(label_dir).items():
        old = json.loads((source / 'summary.json').read_text())
        path = Path(out_dir) / run_set / name / 'summary.json'
        c = counts[run_set]
        c['runs'] += 1
        if not path.exists():
            c['not rerun'] += 1
            continue
        new = json.loads(path.read_text())
        c['exhausted'] += new.get('termination') == 'exhausted'
        c['same ticks'] += new.get('ticks') == old.get('ticks')
        c['faster'] += (new.get('ticks') or 1e9) < (old.get('ticks') or 1e9)
        c['slower or no route'] += (new.get('ticks') or 1e9) > (old.get('ticks') or 1e9)
    for run_set, c in sorted(counts.items()):
        print(run_set, dict(c))


if __name__ == '__main__':
    {'run': run, 'compare': compare}[sys.argv[1]](*sys.argv[2:])
