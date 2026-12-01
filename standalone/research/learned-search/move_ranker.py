"""Per-move ranker on the per-move dataset (`moves_dataset.py`), against two rule baselines (plan "Next steps" 3).

python research/learned-search/move_ranker.py LABEL_DIR MOVES_DIR [OUT_JSON]

Needs LightGBM and numpy (the training environment). A state's candidates are the moves the search's screen allows
(the others are provably impossible). Its positives are the allowed moves an arrival took toward a useful arrival
(`labels.py`). Its negatives for training are the other allowed moves (`labelAll`: at run time the model ranks them
all), or in a variant only those the search itself generated there (`label`: with search records, the moves it
recorded; without, the rebuilt `offered` flag). States without a positive or with a single candidate are left out of
training and scoring. With search records (a rerun,
`oracle_rerun.py`), the moves the search solved or proved impossible are exact negatives, too few to train on (the
search rarely solves an alternative), so they check the scores instead.

Scores, each ranking a state's candidates:
- `generator`: the generators' order (what the search tries first).
- `progress`: most progress toward the frame's guide point first, ties by fewer ticks.
- `model`: LightGBM lambdarank on the move's and the state's facts; folds leave one map family out (as `train.py`).
  Three variants: negatives from the generated moves only, without the state's facts, and with its solved speed.

Metrics per score: top-1 (the best-ranked candidate is a positive), recall at 2 and 3, mean reciprocal rank of the
best-ranked positive, among every allowed move; split by whether a positive is a run tick or a jump, and per family;
then among the moves the search generated only, and among the exact negatives only.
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
            'forward', 'sideways', 'backward', 'unreachedSide', 'candidates', 'routeProgress')
# The state's own facts (`frame::state_facts`), shared by its candidates: how long it has run, how it landed, how far
# its face reaches toward the guide point, how far that is, and how much of the frame's route is left.
STATE_FEATURES = ('groundTicks', 'airTicks', 'depth', 'gap', 'routeLeft')
# The state's speed from its own node solve (the decision velocity the search has before it picks a child), where
# that solve was feasible: its size and its component toward the guide point. Only in a variant: it adds 0.005 top-1
# and costs 0.072 on the exact negatives (results/move-ranker.md).
SOLVED_FEATURES = ('speed', 'speedAlong')
FEATURES += STATE_FEATURES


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
    """Per state: its candidates (allowed moves) with labels 1 (positive), 0 (negative) or None (unlabelled):
    `label` takes negatives from the moves the search generated there, `labelAll` from every allowed move.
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
            # With search records, the search generated exactly the moves it recorded; without, the rebuilt offer.
            record = move.get('record')
            generated = bool(record) if 'record' in move else move.get('offered', True)
            if index in positive:
                label = label_all = exact = 1
            elif index in taken:
                label = label_all = exact = None  # taken toward an arrival that was not useful
            else:
                label, label_all = (0 if generated else None), 0
                # With search records, only what the search solved or proved impossible is an exact negative.
                exact = 0 if record and record['class'] in NEGATIVE_CLASSES else None
            candidates.append({'index': index, 'move': move['move'], 'facts': move['facts'], 'label': label,
                               'labelAll': label_all, 'exact': exact, 'generated': generated})
        if positive and len(candidates) > 1:
            groups.append({'set': run_set, 'run': run, 'family': FAMILIES.get(run_set, run_set),
                           'frame': state['frame'], 'tick': state['tick'], 'state': state.get('facts') or {},
                           'candidates': candidates})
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
    solved = group['state'].get('solved') or {}
    speeds = {key: nan_if_none(solved.get(key)) if solved.get('status') == 'feasible' else math.nan
              for key in SOLVED_FEATURES}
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
            'candidates': len(facts), 'routeProgress': nan_if_none(f.get('routeProgress')),
            **{key: nan_if_none(group['state'].get(key)) for key in STATE_FEATURES}, **speeds})
    return out


def nan_if_none(value):
    return math.nan if value is None else value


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


def fit(groups, label='label', columns=FEATURES, rows=None):
    """A lambdarank model on the groups' labelled candidates."""
    import lightgbm
    import numpy as np
    columns = list(columns)
    rows = rows or [features(g) for g in groups]
    x, y, sizes = [], [], []
    for group, row in zip(groups, rows):
        kept = [j for j, c in enumerate(group['candidates']) if c[label] is not None]
        if len(kept) < 2:
            continue
        x.extend([row[j][k] for k in columns] for j in kept)
        y.extend(group['candidates'][j][label] for j in kept)
        sizes.append(len(kept))
    data = lightgbm.Dataset(np.array(x, dtype=float), np.array(y), group=sizes, feature_name=columns,
                            categorical_feature=['kind'])
    return lightgbm.train({'objective': 'lambdarank', 'learning_rate': 0.05, 'num_leaves': 15,
                           'min_data_in_leaf': 20, 'verbose': -1, 'seed': 1}, data, num_boost_round=200)


def predict(model, row, columns=FEATURES):
    import numpy as np
    return list(model.predict(np.array([[r[k] for k in columns] for r in row], dtype=float)))


def model_scores(groups, label='label', columns=FEATURES):
    columns = list(columns)
    rows = [features(g) for g in groups]
    scores = [None] * len(groups)
    for family in sorted({g['family'] for g in groups}):
        train = [i for i, g in enumerate(groups) if g['family'] != family]
        model = fit([groups[i] for i in train], label, columns, [rows[i] for i in train])
        for i, g in enumerate(groups):
            if g['family'] == family:
                scores[i] = predict(model, rows[i], columns)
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
    # The positive ranked among a subset of each state's candidates: the moves the search generated there, and (the
    # check against search records) in the states with an exact negative, the exact negatives (moves the search
    # solved or proved impossible).
    subsets = {'generated moves': lambda c: c['label'] == 1 or c['generated'],
               'exact negatives': lambda c: c['exact'] is not None}
    for split, keep in subsets.items():
        kept = [(i, [j for j, c in enumerate(g['candidates']) if keep(c)]) for i, g in enumerate(groups)]
        kept = [(i, js) for i, js in kept if any(groups[i]['candidates'][j]['label'] != 1 for j in js)]
        sub = [{'candidates': [groups[i]['candidates'][j] for j in js]} for i, js in kept]
        out[split] = {name: metrics(sub, [[scores[i][j] for j in js] for i, js in kept])
                      for name, scores in by_score.items()}
    return out


def main(label_dir, moves_dir, out_json=None):
    groups = state_groups(read_states(moves_dir), arrival_labels(label_dir))
    by_score = {'generator': [generator_scores(g) for g in groups],
                'progress': [progress_scores(g) for g in groups],
                'model': model_scores(groups, 'labelAll'),
                'model, negatives generated only': model_scores(groups),
                'model, no state facts': model_scores(groups, 'labelAll',
                                                      [f for f in FEATURES if f not in STATE_FEATURES]),
                'model, with solved speed': model_scores(groups, 'labelAll', FEATURES + SOLVED_FEATURES)}
    result = report(groups, by_score)
    for split, scores in result.items():
        print(split)
        for name, m in scores.items():
            if m['states']:
                print(f"  {name:37} states {m['states']:5}  top1 {m['top1']:.3f}  r2 {m['recall2']:.3f}"
                      f"  r3 {m['recall3']:.3f}  mrr {m['mrr']:.3f}")
    if out_json:
        Path(out_json).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
