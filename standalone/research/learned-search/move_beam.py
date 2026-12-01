"""Model-scored variants over a frame, no solves (plan "Next steps" 3, the Real11 b19 + b20 retry).

python research/learned-search/move_beam.py LABEL_DIR MOVES_DIR CASE PREFIX STAGES OUT_MD WIDTH DEPTH [REFERENCE]

Trains the move ranker (`move_ranker.fit`) on every state of the per-move dataset, then expands the states after the
program PREFIX builds ('|'-separated moves, as `frame_facts sequence` names them) with `frame_facts expand`. STAGES
are the frames ahead as the search's guide plan splits them, '/'-separated, each `ANCHOR=x,z;x,z;...`: the anchor it
ends on and its guide points (the last one the target); a state's facts are measured against the route of the stage
it is in, and landing on the stage's anchor starts the next. Each state's allowed moves (those the search's screen
does not rule out) get the model's scores, turned into a distribution per state (softmax); moves with one
description (variants that differ only in rows) share their mass. A variant's score is the sum of its moves'
log-probabilities. The WIDTH best partial variants are kept per step; a variant ends when it lands on the last
stage's anchor, or after DEPTH moves (the best unfinished ones are written when none finishes). REFERENCE ('|'-separated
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


def expand(case, sequences, route):
    """Per sequence ('|'-joined moves), the `frame_facts expand` line of its end state."""
    with tempfile.TemporaryDirectory() as tmp:
        src, out = Path(tmp) / 'sequences.txt', Path(tmp) / 'out.jsonl'
        src.write_text(''.join(s + '\n' for s in sequences))
        subprocess.run([str(FRAME_FACTS), 'expand', str(case), str(src), route, str(out)],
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


def stage_of(stages, steps):
    """How many of the stages' anchors the steps have landed on, in order."""
    stage = 0
    for s in steps:
        if stage < len(stages) and s['onto'] == stages[stage][0]:
            stage += 1
    return stage


def expand_staged(case, prefix, stages, step_lists):
    """`expand` for each list of steps, against the route of the stage it is in."""
    out = [None] * len(step_lists)
    for stage, (_, route) in enumerate(stages):
        idx = [i for i, steps in enumerate(step_lists) if stage_of(stages, steps) == stage]
        if idx:
            lines = expand(case, ['|'.join(prefix + [s['move'] for s in step_lists[i]]) for i in idx], route)
            for i, line in zip(idx, lines):
                out[i] = line
    return out


def beam(model, case, prefix, stages, width, depth):
    frontier, finished = [(0.0, [])], []
    for _ in range(depth):
        lines = expand_staged(case, prefix, stages, [steps for _, steps in frontier])
        pool = []
        for (score, steps), line in zip(frontier, lines):
            if 'error' in line:
                continue
            for name, (logp, facts, rank) in distribution(model, line).items():
                step = {'move': name, 'logp': logp, 'rank': rank, 'ticks': facts['ticks'], 'onto': facts['onto']}
                variant = (score + logp, steps + [step])
                (finished if stage_of(stages, variant[1]) == len(stages) else pool).append(variant)
        if not pool:
            break
        frontier = sorted(pool, key=lambda v: -v[0])[:width]
    return sorted(finished, key=lambda v: -v[0]), frontier


def reference_score(model, case, prefix, stages, moves):
    # One state at a time: its stage depends on where the moves before it land.
    named = [{'move': m, 'onto': None} for m in moves]
    steps = []
    for i, move in enumerate(moves):
        [line] = expand_staged(case, prefix, stages, [named[:i]])
        dist = {} if 'error' in line else distribution(model, line)
        logp, facts, rank = dist.get(move, (-math.inf, {'ticks': None, 'onto': None}, None))
        named[i]['onto'] = facts['onto']  # the stage of the later states depends on where this move lands
        steps.append({'move': move, 'logp': logp, 'rank': rank, 'allowed': len(dist), 'ticks': facts['ticks'],
                      'onto': facts['onto']})
    return sum(s['logp'] for s in steps), steps


def variant_table(variants):
    out = ['| # | Score | Ticks | Moves (rank of each at its state) |', '|---|---|---|---|']
    for i, (score, steps) in enumerate(variants, 1):
        moves = ' · '.join(f"{s['move']} ({s['rank']})" for s in steps)
        out.append(f"| {i} | {score:.2f} | {sum(s['ticks'] for s in steps)} | {moves} |")
    return out


def markdown(finished, frontier, reference):
    out = variant_table(finished)
    if not finished:
        out += ['', 'None finished; the last step\'s best unfinished variants:', ''] + variant_table(frontier[:10])
    if reference:
        score, steps = reference
        out += ['', f'Reference: score {score:.2f}', '', '| Move | Rank | Allowed | Log-probability |',
                '|---|---|---|---|']
        out += [f"| {s['move']} | {s['rank']} | {s['allowed']} | {s['logp']:.2f} |" for s in steps]
    return '\n'.join(out) + '\n'


def main(label_dir, moves_dir, case, prefix, stages, out_md, width, depth, reference=None):
    groups = move_ranker.state_groups(move_ranker.read_states(moves_dir), move_ranker.arrival_labels(label_dir))
    model = move_ranker.fit(groups, 'labelAll')
    prefix = prefix.split('|')
    stages = [tuple(stage.split('=', 1)) for stage in stages.split('/')]
    finished, frontier = beam(model, case, prefix, stages, int(width), int(depth))
    ref = reference_score(model, case, prefix, stages, reference.split('|')) if reference else None
    Path(out_md).write_text(markdown(finished, frontier, ref))
    Path(out_md).with_suffix('.json').write_text(json.dumps({'finished': finished, 'frontier': frontier,
                                                             'reference': ref}, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
