"""Baseline features for the training rows of `labels.py`, from recorded solver values only.

python research/learned-search/features.py LABEL_DIR

Writes `LABEL_DIR/dataset.jsonl`: each label row plus a `features` object. The hold decision is made before the
candidate is solved, so nothing here reads the candidate's own solved values. The horizontal state is its parent's
solved decision point and move (the frame's start: the run's initial state, or the previous frame's arrival from its
witness). The candidate contributes only what its program fixes before the solve: the ticks it adds, their jumps and
ground ticks, its units and their cases, its vertical profile, and the minimum-run key that generated it.
"""
import gzip
import importlib.util
import json
import math
import sys
from pathlib import Path

spec = importlib.util.spec_from_file_location('labels', Path(__file__).with_name('labels.py'))
labels = importlib.util.module_from_spec(spec)
spec.loader.exec_module(labels)


def frame_starts(run):
    """Per frame id: (node id, tick, (x, z), (vx, vz), turnaround) of the state the frame starts from; the turnaround
    flag is a node's and unknown (None) at a frame start."""
    by_id = {frame['id']: frame for frame in run['frames']}
    starts = {}
    for frame in run['frames']:
        if frame['parent'] is None:
            initial = run['initial']
            starts[frame['id']] = (None, 0, (initial['position'][0], initial['position'][2]),
                                   (initial['velocity'][0], initial['velocity'][2]), None)
            continue
        parent = by_id[frame['parent']['frame']]
        record = next(r for r in parent['records'] if r['id'] == frame['parent']['candidate'])
        track, tick = record['witness'], record['ticks']
        starts[frame['id']] = (record['node'], tick, tuple(track['positions'][tick]),
                               tuple(track['velocity'][tick]), None)
    return starts


def parent_state(frame, start, key):
    if key == start[0]:
        return start[1:]
    program = frame['nodes'][key]['program']
    return (program['decisionPointTick'], tuple(program['decisionPoint']), tuple(program['decisionVelocity']),
            program['decisionTurnaround'])


def features(run, frame, start, row, program):
    tick, point, move, turnaround = parent_state(frame, start, row['parent'])
    profile = program['profile']
    end = profile['duration']
    jump, grounded, height = profile['jump'], profile['grounded'], profile['position']
    guide = frame['guide']['points']
    (ax, ay, az), (bx, by, bz) = guide[0], guide[-1]
    leg = math.hypot(bx - ax, bz - az)
    ux, uz = ((bx - ax) / leg, (bz - az) / leg) if leg > 1e-9 else (0.0, 0.0)
    rx, rz = point[0] - ax, point[1] - az
    added_units = [unit for unit in program['movementUnits'] if unit['start'] >= tick]
    out = {
        'tick': tick, 'frameTicks': tick - start[1],
        'ticksAdded': end - tick,
        'jumpsAdded': sum(jump[tick:end]), 'groundTicksAdded': sum(grounded[tick:end]),
        'unitsAdded': len(added_units),
        'lastUnitType': added_units[-1]['type'] if added_units else None,
        'lastUnitCase': added_units[-1].get('case') if added_units else None,
        'casesAdded': [unit['case'] for unit in added_units if unit.get('case')],
        'jumps': sum(jump[:tick]), 'groundTicks': sum(grounded[:tick]),
        'runTicks': sum(g and not j for g, j in zip(grounded[:tick], jump[:tick])),
        'steppingUnits': sum(unit['type'] == 'stepping' for unit in program['movementUnits'] if unit['start'] < tick),
        'ceilingUnits': sum(unit['type'] == 'ceiling' for unit in program['movementUnits'] if unit['start'] < tick),
        'speed': math.hypot(*move), 'speedAlong': move[0] * ux + move[1] * uz,
        'speedAcross': move[1] * ux - move[0] * uz,
        'along': rx * ux + rz * uz, 'across': rz * ux - rx * uz, 'legLength': leg,
        'toGo': leg - (rx * ux + rz * uz), 'toTarget': math.hypot(bx - point[0], bz - point[1]),
        'heightToTarget': by - height[min(tick, len(height) - 1)],
        'heightAdded': height[min(end, len(height) - 1)] - height[min(tick, len(height) - 1)],
        'turnaround': turnaround,
        'minimumRun': row['minimumRun'], 'kind': row['kind'], 'depth': row['depth'],
        'frameIndex': frame['index'],
        'anchorsLeft': max(f['index'] for f in run['frames']) - frame['index'],
    }
    return out


def build(label_dir):
    out = Path(label_dir)
    with open(out / 'dataset.jsonl', 'w') as handle:
        for path in sorted((out / 'runs').glob('*/*.json.gz')):
            with gzip.open(path, 'rt') as source:
                run = json.load(source)
            starts = frame_starts(run)
            frames = {frame['id']: frame for frame in run['frames']}
            for row in labels.label_run(run):
                frame = frames[row['frame']]
                if row['kind'] == 'node':
                    program = frame['nodes'][row['id']]['program']
                else:
                    program = next(r['program'] for r in frame['records'] if r['id'] == row['id'])
                record = {'set': path.parent.name, 'run': path.name[:-len('.json.gz')], **row,
                          'features': features(run, frame, starts[frame['id']], row, program)}
                handle.write(json.dumps(record) + '\n')


if __name__ == '__main__':
    build(sys.argv[1])
