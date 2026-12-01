# Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
"""Baseline hold model and its offline replay, on the dataset `features.py` writes.

python research/learned-search/train.py LABEL_DIR [--without-graph]

Needs LightGBM and numpy (not the solver's environment). The model uses the `graph*` lookahead features unless
`--without-graph` is given; results go to `train-results.json` or `train-results-without-graph.json`. Folds leave one map family out: the IP
tier, the Launchpad tier (P2), the MAP-Elites archive (P3, whose mutants share parents, so both archive runs stay
together) and the random baselines; each family's rows are scored by a model trained on the others.

Replay: in every frame, hold the topmost rows (nodes or arrivals) scored below a threshold; turnaround rows are never
held. A held row saves its subtree's solves. When the frame's chosen arrival is held, the frame takes its earliest
remaining feasible arrival (the loss is the tick difference, if later); when no feasible arrival remains, the frame
fails, its holds come back and it saves nothing. Each score is reported two ways:
- `nested`: each family replayed at the threshold that saves the most with no frame changed on the other families.
  This is the honest number.
- `tuned`: thresholds swept on the scored rows themselves, at the most solves saved with no frame changed, and with
  at most 1% and 5% of frames changed; an upper bound, since the threshold sees the rows it is judged on.

Scores:
- `model`: the predicted chance that the row is `useful`.
- `ticks`: the later a candidate ends in its frame, the lower.
- `hand`: jumps added per tick added, minus the distance across the guide leg per leg length; a stand-in for the
  hand-written heuristic (jumps up, detours down), with weights of my choosing.
"""
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import lightgbm
import numpy as np

FAMILIES = {'ip': 'ip', 'p2a': 'p2', 'p2b': 'p2', 'p3a1': 'p3', 'p3a2': 'p3', 'p3b1': 'random', 'p3b2': 'random'}
NUMERIC = ('tick', 'frameTicks', 'ticksAdded', 'jumpsAdded', 'groundTicksAdded', 'unitsAdded', 'jumps',
           'groundTicks', 'runTicks', 'steppingUnits', 'ceilingUnits', 'speed', 'speedAlong', 'speedAcross', 'along',
           'across', 'legLength', 'toGo', 'toTarget', 'heightToTarget', 'heightAdded', 'depth', 'frameIndex',
           'anchorsLeft')
GRAPH = ('graphJumps', 'graphTicks', 'graphOut', 'airborne')
CATEGORICAL = ('minimumRun', 'kind', 'lastUnitType', 'lastUnitCase')
THRESHOLD_STEPS = 200


def load(label_dir):
    with open(Path(label_dir) / 'dataset.jsonl') as handle:
        return [json.loads(line) for line in handle]


def matrix(rows, numeric):
    cases = sorted({case for row in rows for case in row['features']['casesAdded']})
    levels = {name: sorted({str(row['features'][name]) for row in rows}) for name in CATEGORICAL}
    columns = list(numeric) + ['turnaround'] + list(CATEGORICAL) + ['case_' + case for case in cases]
    data = []
    for row in rows:
        f = row['features']
        turnaround = math.nan if f['turnaround'] is None else float(f['turnaround'])
        data.append([float(f[name]) for name in numeric] + [turnaround] +
                    [float(levels[name].index(str(f[name]))) for name in CATEGORICAL] +
                    [float(f['casesAdded'].count(case)) for case in cases])
    return np.array(data), columns


def model_scores(rows, numeric):
    x, columns = matrix(rows, numeric)
    y = np.array([row['useful'] for row in rows], dtype=float)
    family = np.array([FAMILIES[row['set']] for row in rows])
    scores = np.full(len(rows), math.nan)
    importance = defaultdict(float)
    for held_out in sorted(set(family)):
        train, test = family != held_out, family == held_out
        data = lightgbm.Dataset(x[train], y[train], feature_name=columns, categorical_feature=list(CATEGORICAL))
        model = lightgbm.train({'objective': 'binary', 'learning_rate': 0.05, 'num_leaves': 15,
                                'min_data_in_leaf': 20, 'is_unbalance': True, 'verbose': -1}, data,
                               num_boost_round=300)
        scores[test] = model.predict(x[test])
        for name, gain in zip(columns, model.feature_importance('gain')):
            importance[name] += float(gain)
    return scores, dict(sorted(importance.items(), key=lambda item: -item[1]))


def hand_scores(rows):
    out = []
    for row in rows:
        f = row['features']
        out.append(f['jumpsAdded'] / max(f['ticksAdded'], 1) - abs(f['across']) / max(f['legLength'], 1))
    return np.array(out)


def frames_of(rows):
    frames = defaultdict(list)
    for i, row in enumerate(rows):
        frames[(row['set'], row['run'], row['frame'])].append(i)
    return list(frames.values())


def replay(rows, frames, scores, threshold):
    saved = failed = changed = route_hit = ticks_lost = 0
    for members in frames:
        ids = {rows[i]['id']: i for i in members}
        nodes = {rows[i]['id'] for i in members if rows[i]['kind'] == 'node'}

        def held(i):
            while True:
                row = rows[i]
                if not row['features']['turnaround'] and scores[i] < threshold:
                    return True
                if row['parent'] not in nodes:
                    return False
                i = ids[row['parent']]

        held_rows = {i for i in members if held(i)}
        top = [i for i in held_rows if rows[i]['parent'] not in nodes or ids[rows[i]['parent']] not in held_rows]
        arrivals = [i for i in members if rows[i]['kind'] == 'arrival']
        left = [rows[i]['subtreeArrival'] for i in arrivals if i not in held_rows and rows[i]['status'] == 'feasible']
        if not top:
            continue
        if not left:
            failed += 1
            continue
        saved += sum(rows[i]['subtreeSolves'] for i in top)
        chosen = rows[members[0]]['chosenArrival']
        if any(rows[i]['chosen'] for i in held_rows):
            changed += 1
            ticks_lost += max(0, min(left) - chosen)
        route_hit += any(rows[i]['onRoute'] and i in held_rows for i in arrivals)
    return {'saved': saved, 'failed': failed, 'changed': changed, 'routeHit': route_hit, 'ticksLost': ticks_lost}


def sweep(rows, frames, scores):
    eligible = np.array([not row['features']['turnaround'] for row in rows])
    cuts = np.unique(np.quantile(scores[eligible], np.linspace(0, 1, THRESHOLD_STEPS + 1)))
    return [{'threshold': float(cut), **replay(rows, frames, scores, cut)} for cut in cuts]


def summarize(points, total, frame_count):
    out = {}
    for name, limit in (('noLoss', 0), ('loss1pct', 0.01), ('loss5pct', 0.05)):
        ok = [p for p in points if p['changed'] <= limit * frame_count and (limit > 0 or p['routeHit'] == 0)]
        best = max(ok, key=lambda p: p['saved'], default=None)
        out[name] = best and {**best, 'savedShare': best['saved'] / total}
    return out


def evaluate_part(rows, scores):
    frames = frames_of(rows)
    total = 0
    for members in frames:
        nodes = {rows[i]['id'] for i in members if rows[i]['kind'] == 'node'}
        total += sum(rows[i]['subtreeSolves'] for i in members if rows[i]['parent'] not in nodes)
    return {'frames': len(frames), 'solves': total, **summarize(sweep(rows, frames, scores), total, len(frames))}


def evaluate(rows, scores):
    report = {'all': evaluate_part(rows, scores)}
    for family in sorted(set(FAMILIES.values())):
        keep = [i for i, row in enumerate(rows) if FAMILIES[row['set']] == family]
        if keep:
            report[family] = evaluate_part([rows[i] for i in keep], scores[keep])
    return report


def nested(rows, scores):
    """Each family replayed at the no-loss threshold chosen on the other families."""
    family = np.array([FAMILIES[row['set']] for row in rows])
    total = {'saved': 0, 'solves': 0, 'failed': 0, 'changed': 0, 'routeHit': 0, 'ticksLost': 0}
    parts = {}
    for held_out in sorted(set(family)):
        other = [i for i in range(len(rows)) if family[i] != held_out]
        other_rows = [rows[i] for i in other]
        other_frames = frames_of(other_rows)
        best = summarize(sweep(other_rows, other_frames, scores[other]), 1, len(other_frames))['noLoss']
        mine = [i for i in range(len(rows)) if family[i] == held_out]
        mine_rows = [rows[i] for i in mine]
        result = replay(mine_rows, frames_of(mine_rows), scores[mine], best['threshold'])
        result['solves'] = evaluate_part(mine_rows, scores[mine])['solves']
        parts[held_out] = {'threshold': best['threshold'], **result}
        for key in total:
            total[key] += result[key]
    return {'total': {**total, 'savedShare': total['saved'] / total['solves']}, **parts}


def main(label_dir, *flags):
    rows = load(label_dir)
    with_graph = '--without-graph' not in flags
    model, importance = model_scores(rows, NUMERIC + GRAPH if with_graph else NUMERIC)
    ticks = -np.array([row['features']['frameTicks'] + row['features']['ticksAdded'] for row in rows], dtype=float)
    report = {'rows': len(rows), 'positives': sum(row['useful'] for row in rows),
              'scores': {name: {'nested': nested(rows, scores), 'tuned': evaluate(rows, scores)}
                         for name, scores in (('model', model), ('ticks', ticks), ('hand', hand_scores(rows)))},
              'importance': importance}
    text = json.dumps(report, indent=1)
    Path(label_dir, 'train-results.json' if with_graph else 'train-results-without-graph.json').write_text(text)
    for name, result in report['scores'].items():
        for family, part in result['nested'].items():
            print(name, 'nested', family, f"saved {part['saved']}/{part['solves']} changed {part['changed']} "
                  f"routeHit {part['routeHit']} failed {part['failed']}")
        for family, part in result['tuned'].items():
            cells = [f"{key} {part[key]['saved']}/{part['solves']}" if part.get(key) else f'{key} -'
                     for key in ('noLoss', 'loss1pct', 'loss5pct')]
            print(name, 'tuned', family, *cells)


if __name__ == '__main__':
    main(*sys.argv[1:])
