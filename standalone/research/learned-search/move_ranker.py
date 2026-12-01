"""Per-move ranker on the per-move dataset (`moves_dataset.py`), against two rule baselines (plan "Next steps" 3).

python research/learned-search/move_ranker.py LABEL_DIR MOVES_DIR [OUT_JSON]

Needs LightGBM and numpy (the training environment). A state's candidates are the moves the search's screen allows
(the others are provably impossible). Its positives are the allowed moves an arrival took toward a useful arrival
(`labels.py`). Its negatives for training are the other allowed moves the search itself offered there (a move's
`offered` flag), or every other allowed move when there is no flag; the rest are unlabelled. States without a positive
or with a single candidate are left out of training and scoring. With search records (a rerun, `oracle_rerun.py`),
the moves the search solved or proved impossible are exact negatives, too few to train on (the search rarely solves
an alternative), so they check the scores instead: the `exact negatives` split ranks the positive among them only.

Scores, each ranking a state's candidates:
- `generator`: the generators' order (what the search tries first).
- `progress`: most progress toward the frame's guide point first, ties by fewer ticks.
- `model`: LightGBM lambdarank on the move's facts; folds leave one map family out (as `train.py`).

Metrics per score: top-1 (the best-ranked candidate is a positive), recall at 2 and 3, mean reciprocal rank of the
best-ranked positive; overall, split by whether a positive is a run tick or a jump, and per family.
"""
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

FAMILIES = {'ip': 'ip', 'p2a': 'p2', 'p2b': 'p2', 'p3a1': 'p3', 'p3a2': 'p3', 'p3b1': 'random', 'p3b2': 'random'}
KINDS = ('run', 'jump', 'slab_boost', 'normal_step', 'blip', 'blip_up', 'grind', 'corner_jump_cancel', 'corner_blip',
         'corner_blip_up', 'ceiling')
# Record classes that make an untaken move a negative: the search solved it, or proved it impossible. The others
# (an unknown solve, the search's own pruning, never checked) leave it unlabelled.
NEGATIVE_CLASSES = ('solved_feasible', 'solved_infeasible', 'physics_impossible')
FEATURES = ('kind', 'ticks', 'jumps', 'airborne', 'progress', 'offset', 'progressGap', 'progressRank', 'extraTicks',
            'forward', 'sideways', 'backward', 'unreachedSide', 'candidates')


def arrival_labels(label_dir):
    """(set, run, record id) -> True when the arrival is useful."""
    out = {}
    with open(Path(label_dir) / 'labels.jsonl') as handle:
        for line in handle:
            row = json.loads(line)
            if row['kind'] == 'arrival':
                out[(row['set'], row['run'], row['id'])] = row['useful']
    return out


def state_groups(states, useful):
    """Per state: its candidates (allowed moves) with label 1 (positive), 0 (negative) or None (unlabelled).
    `states` yields (set, run, state) and `useful` maps (set, run, record) to a bool."""
    groups = []
    for run_set, run, state in states:
        positive = {t['move'] for t in state['taken']
                    if any(useful.get((run_set, run, record)) for record in t['records'])}
        taken = {t['move'] for t in state['taken']}
        candidates = []
        for index, move in enumerate(state['moves']):
            if move.get('screen') is not None:
                continue
            if index in positive:
                label = exact = 1
            elif index in taken:
                label = exact = None  # taken toward an arrival that was not useful
            else:
                label = 0 if move.get('offered', True) else None  # never offered by the search: unlabelled
                # With search records, only what the search solved or proved impossible is an exact negative.
                record = move.get('record')
                exact = 0 if record and record['class'] in NEGATIVE_CLASSES else None
            candidates.append({'index': index, 'move': move['move'], 'facts': move['facts'], 'label': label,
                               'exact': exact})
        if positive and len(candidates) > 1:
            groups.append({'set': run_set, 'run': run, 'family': FAMILIES.get(run_set, run_set),
                           'frame': state['frame'], 'tick': state['tick'], 'candidates': candidates})
    return groups


def features(group):
    """One feature dict per candidate, from its facts and its state's other candidates."""
    facts = [c['facts'] for c in group['candidates']]
    progress = [f['progress'] for f in facts if f['progress'] is not None]
    best = max(progress) if progress else None
    fewest = defaultdict(lambda: math.inf)
    for f in facts:
        if f['onto'] is not None:
            fewest[f['onto']] = min(fewest[f['onto']], f['ticks'])
    order = sorted({p for p in progress}, reverse=True)
    out = []
    for f in facts:
        entries = f['entries'] or []
        headings = defaultdict(int)
        for e in entries:
            headings[e['heading']] += 1
        out.append({
            'kind': KINDS.index(f['kind']) if f['kind'] in KINDS else len(KINDS),
            'ticks': f['ticks'], 'jumps': int(bool(f['jumps'])), 'airborne': int(f['onto'] is None),
            'progress': f['progress'] if f['progress'] is not None else math.nan,
            'offset': f['offset'] if f['offset'] is not None else math.nan,
            'progressGap': best - f['progress'] if best is not None and f['progress'] is not None else math.nan,
            'progressRank': order.index(f['progress']) if f['progress'] is not None else math.nan,
            'extraTicks': f['ticks'] - fewest[f['onto']] if f['onto'] is not None else math.nan,
            'forward': headings['forward'], 'sideways': headings['sideways'], 'backward': headings['backward'],
            'unreachedSide': int(any(not e['beyond'] for e in entries)),
            'candidates': len(facts)})
    return out


def generator_scores(group):
    return [-c['index'] for c in group['candidates']]


def progress_scores(group):
    return [(c['facts']['progress'] if c['facts']['progress'] is not None else -math.inf) - 1e-3 * c['facts']['ticks']
            for c in group['candidates']]


def rank_of_positive(group, scores):
    """1-based rank of the best-ranked positive (stable on ties: earlier candidates first)."""
    order = sorted(range(len(scores)), key=lambda i: -scores[i])
    for rank, i in enumerate(order, 1):
        if group['candidates'][i]['label'] == 1:
            return rank
    return None


def metrics(groups, scores):
    ranks = [rank_of_positive(g, s) for g, s in zip(groups, scores)]
    ranks = [r for r in ranks if r is not None]
    n = len(ranks)
    if not n:
        return {'states': 0}
    return {'states': n, 'top1': sum(r == 1 for r in ranks) / n, 'recall2': sum(r <= 2 for r in ranks) / n,
            'recall3': sum(r <= 3 for r in ranks) / n, 'mrr': sum(1 / r for r in ranks) / n}


def model_scores(groups):
    import lightgbm
    import numpy as np
    columns = list(FEATURES)
    rows = [features(g) for g in groups]
    scores = [None] * len(groups)
    for family in sorted({g['family'] for g in groups}):
        train = [i for i, g in enumerate(groups) if g['family'] != family]
        test = [i for i, g in enumerate(groups) if g['family'] == family]
        x, y, sizes = [], [], []
        for i in train:
            kept = [j for j, c in enumerate(groups[i]['candidates']) if c['label'] is not None]
            if len(kept) < 2:
                continue
            x.extend([rows[i][j][k] for k in columns] for j in kept)
            y.extend(groups[i]['candidates'][j]['label'] for j in kept)
            sizes.append(len(kept))
        data = lightgbm.Dataset(np.array(x, dtype=float), np.array(y), group=sizes, feature_name=columns,
                                categorical_feature=['kind'])
        model = lightgbm.train({'objective': 'lambdarank', 'learning_rate': 0.05, 'num_leaves': 15,
                                'min_data_in_leaf': 20, 'verbose': -1, 'seed': 1}, data, num_boost_round=200)
        for i in test:
            scores[i] = list(model.predict(np.array([[r[k] for k in columns] for r in rows[i]], dtype=float)))
    return scores


def read_states(moves_dir):
    for path in sorted(Path(moves_dir).glob('*/*.jsonl')):
        with open(path) as handle:
            for line in handle:
                yield path.parent.name, path.stem, json.loads(line)


def report(groups, by_score):
    out = {}
    splits = {'all': lambda g: True,
              'run positive': lambda g: any(c['label'] == 1 and c['facts']['kind'] == 'run' for c in g['candidates']),
              'jump positive': lambda g: any(c['label'] == 1 and c['facts']['jumps'] for c in g['candidates'])}
    for family in sorted({g['family'] for g in groups}):
        splits['family ' + family] = lambda g, family=family: g['family'] == family
    for split, keep in splits.items():
        idx = [i for i, g in enumerate(groups) if keep(g)]
        out[split] = {name: metrics([groups[i] for i in idx], [scores[i] for i in idx])
                      for name, scores in by_score.items()}
    # The check against search records: in the states with an exact negative (a move the search solved or proved
    # impossible), the positive ranked among the positives and exact negatives only.
    exact = [(i, [j for j, c in enumerate(g['candidates']) if c['exact'] is not None]) for i, g in enumerate(groups)
             if any(c['exact'] == 0 for c in g['candidates'])]
    exact_groups = [{'candidates': [dict(groups[i]['candidates'][j], label=groups[i]['candidates'][j]['exact'])
                                    for j in kept]} for i, kept in exact]
    out['exact negatives'] = {name: metrics(exact_groups, [[scores[i][j] for j in kept] for i, kept in exact])
                              for name, scores in by_score.items()}
    return out


def main(label_dir, moves_dir, out_json=None):
    groups = state_groups(read_states(moves_dir), arrival_labels(label_dir))
    by_score = {'generator': [generator_scores(g) for g in groups],
                'progress': [progress_scores(g) for g in groups],
                'model': model_scores(groups)}
    result = report(groups, by_score)
    for split, scores in result.items():
        print(split)
        for name, m in scores.items():
            if m['states']:
                print(f"  {name:9} states {m['states']:5}  top1 {m['top1']:.3f}  r2 {m['recall2']:.3f}"
                      f"  r3 {m['recall3']:.3f}  mrr {m['mrr']:.3f}")
    if out_json:
        Path(out_json).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
