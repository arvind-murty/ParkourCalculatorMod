"""Model-scored variants over a frame, no solves (plan "Next steps" 3, the Real11 b19 + b20 retry).

python research/learned-search/move_beam.py LABEL_DIR MOVES_DIR CASE PREFIX TARGET_X TARGET_Z GOAL OUT_MD WIDTH DEPTH [REFERENCE]

Trains the move ranker (`move_ranker.fit`) on every state of the per-move dataset, then expands the states after the
program PREFIX builds ('|'-separated moves, as `frame_facts sequence` names them) with `frame_facts expand`, against
the guide point (TARGET_X, TARGET_Z). Each state's allowed moves (those the search's screen does not rule out) get the
model's scores, turned into a distribution per state (softmax); moves with one description (variants that differ
only in rows) share their mass. A variant's score is the sum of its moves' log-probabilities. The WIDTH best partial
variants are kept per step; a variant ends when a move lands on GOAL, or after DEPTH moves. REFERENCE ('|'-separated
moves after PREFIX) is scored along its own states. Writes the finished variants, best first, to OUT_MD and the raw
beam beside it as JSON.
"""
import importlib.util
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
FRAME_FACTS = HERE.parents[1] / 'build' / 'learned-search' / 'frame_facts'
spec = importlib.util.spec_from_file_location('move_ranker', HERE / 'move_ranker.py')
move_ranker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(move_ranker)


def expand(case, sequences, target):
    """Per sequence ('|'-joined moves), the `frame_facts expand` line of its end state."""
    with tempfile.TemporaryDirectory() as tmp:
        src, out = Path(tmp) / 'sequences.txt', Path(tmp) / 'out.jsonl'
        src.write_text(''.join(s + '\n' for s in sequences))
        subprocess.run([str(FRAME_FACTS), 'expand', str(case), str(src), str(target[0]), str(target[1]), str(out)],
                       check=True)
        return [json.loads(line) for line in out.read_text().splitlines()]


def distribution(model, line):
    """Description -> (log-probability, the move's facts, its rank) over the state's allowed moves."""
    allowed = [m for m in line['moves'] if m['screen'] is None]
    if not allowed:
        return {}
    group = {'state': line['facts'] or {}, 'candidates': [{'facts': m['facts']} for m in allowed]}
    scores = move_ranker.predict(model, move_ranker.features(group))
    top = max(scores)
    total = math.log(sum(math.exp(s - top) for s in scores)) + top
    out = {}
    for m, s in zip(allowed, scores):
        logp = s - total
        if m['move'] in out:
            logp = math.log(math.exp(out[m['move']][0]) + math.exp(logp))
        out[m['move']] = (logp, m['facts'], None)
    order = sorted(out, key=lambda name: -out[name][0])
    return {name: (out[name][0], out[name][1], order.index(name) + 1) for name in out}


def beam(model, case, prefix, target, goal, width, depth):
    frontier, finished = [(0.0, [])], []
    for _ in range(depth):
        lines = expand(case, ['|'.join(prefix + [s['move'] for s in steps]) for _, steps in frontier], target)
        pool = []
        for (score, steps), line in zip(frontier, lines):
            if 'error' in line:
                continue
            for name, (logp, facts, rank) in distribution(model, line).items():
                step = {'move': name, 'logp': logp, 'rank': rank, 'ticks': facts['ticks'], 'onto': facts['onto']}
                (finished if facts['onto'] == goal else pool).append((score + logp, steps + [step]))
        frontier = sorted(pool, key=lambda v: -v[0])[:width]
        if not frontier:
            break
    return sorted(finished, key=lambda v: -v[0])


def reference_score(model, case, prefix, target, moves):
    lines = expand(case, ['|'.join(prefix + moves[:i]) for i in range(len(moves))], target)
    steps = []
    for move, line in zip(moves, lines):
        dist = {} if 'error' in line else distribution(model, line)
        logp, facts, rank = dist.get(move, (-math.inf, {'ticks': None, 'onto': None}, None))
        steps.append({'move': move, 'logp': logp, 'rank': rank, 'allowed': len(dist), 'ticks': facts['ticks'],
                      'onto': facts['onto']})
    return sum(s['logp'] for s in steps), steps


def markdown(finished, reference):
    out = ['| # | Score | Ticks | Moves (rank of each at its state) |', '|---|---|---|---|']
    for i, (score, steps) in enumerate(finished, 1):
        moves = ' · '.join(f"{s['move']} ({s['rank']})" for s in steps)
        out.append(f"| {i} | {score:.2f} | {sum(s['ticks'] for s in steps)} | {moves} |")
    if reference:
        score, steps = reference
        out += ['', f'Reference: score {score:.2f}', '', '| Move | Rank | Allowed | Log-probability |',
                '|---|---|---|---|']
        out += [f"| {s['move']} | {s['rank']} | {s['allowed']} | {s['logp']:.2f} |" for s in steps]
    return '\n'.join(out) + '\n'


def main(label_dir, moves_dir, case, prefix, target_x, target_z, goal, out_md, width, depth, reference=None):
    groups = move_ranker.state_groups(move_ranker.read_states(moves_dir), move_ranker.arrival_labels(label_dir))
    model = move_ranker.fit(groups, 'labelAll')
    prefix, target = prefix.split('|'), (float(target_x), float(target_z))
    finished = beam(model, case, prefix, target, goal, int(width), int(depth))
    ref = reference_score(model, case, prefix, target, reference.split('|')) if reference else None
    Path(out_md).write_text(markdown(finished, ref))
    Path(out_md).with_suffix('.json').write_text(json.dumps({'finished': finished, 'reference': ref}, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
