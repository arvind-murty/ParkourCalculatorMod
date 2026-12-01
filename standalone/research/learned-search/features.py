# Legacy: not in the current learned-search flow; frozen, do not modify (README "Legacy").
"""Baseline features for the training rows of `labels.py`, from recorded solver values only.

python research/learned-search/features.py plans LABEL_DIR AUTO_ANCHORS_BINARY
python research/learned-search/features.py LABEL_DIR

Writes `LABEL_DIR/dataset.jsonl`: each label row plus a `features` object. The hold decision is made before the
candidate is solved, so nothing here reads the candidate's own solved values. The horizontal state is its parent's
solved decision point and move (the frame's start: the run's initial state, or the previous frame's arrival from its
witness). The candidate contributes only what its program fixes before the solve: the ticks it adds, their jumps and
ground ticks, its units and their cases, its vertical profile, and the minimum-run key that generated it.

`plans` writes each run's automatic-anchor jump graph to `LABEL_DIR/plans/<set>/<run>.json` (`auto_anchors --plan`
on the run's case). With it, the `graph*` features give a bare-bones lookahead from the candidate's support block (its
planned landing, or its last landing while airborne) to the frame's anchor: the fewest jumps, the fewest air ticks
(each edge's shortest airtime) and the block's out-degree. The graph over-approximates reach, so both are lower
bounds; they hold no route, ranking or momentum model.
"""
import gzip
import heapq
import importlib.util
import json
import math
import subprocess
import sys
from collections import deque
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


def case_path(run):
    """The case the run solved: the map's `map-auto.json` beside an `oracle` directory, else `<run dir>.json`."""
    source = Path(run['source'])
    return source.parent / 'map-auto.json' if source.name == 'oracle' else Path(str(source) + '.json')


def plans(label_dir, binary):
    out = Path(label_dir)
    scratch = out / 'plans' / 'case.json'
    for path in sorted((out / 'runs').glob('*/*.json.gz')):
        with gzip.open(path, 'rt') as source:
            run = json.load(source)
        target = out / 'plans' / path.parent.name / (path.name[:-len('.json.gz')] + '.json')
        target.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run([binary, '--input', str(case_path(run)), '--output', str(scratch), '--plan', str(target)],
                       check=True, capture_output=True)
    scratch.unlink(missing_ok=True)


class Graph:
    def __init__(self, plan, blocks):
        self.node_of = {block: node['node'] for node in plan['nodes'] for block in node['node'].split('+')}
        self.out = {node['node']: [] for node in plan['nodes']}
        self.into = {node['node']: [] for node in plan['nodes']}
        for edge in plan['edges']:
            self.out[edge['from']].append(edge)
            self.into[edge['to']].append(edge)
        self.block_of_box = {tuple(box): block['id'] for block in blocks for box in block['boxes']}
        self.to_goal = {}

    def distances(self, goal_block):
        """Per graph node: (fewest jumps, fewest air ticks) to the node holding `goal_block`."""
        if goal_block not in self.to_goal:
            goal = self.node_of[goal_block]
            jumps, queue = {goal: 0}, deque([goal])
            while queue:
                node = queue.popleft()
                for edge in self.into[node]:
                    if edge['from'] not in jumps:
                        jumps[edge['from']] = jumps[node] + 1
                        queue.append(edge['from'])
            ticks, heap = {}, [(0, goal)]
            while heap:
                cost, node = heapq.heappop(heap)
                if node in ticks:
                    continue
                ticks[node] = cost
                for edge in self.into[node]:
                    if edge['from'] not in ticks:
                        heapq.heappush(heap, (cost + edge['ticks'], edge['from']))
            self.to_goal[goal_block] = {node: (jumps[node], ticks[node]) for node in jumps}
        return self.to_goal[goal_block]

    def support(self, program):
        """The block the candidate stands on or last left, and whether it is airborne at its end."""
        if program.get('terminalSupport'):
            return program['terminalSupport'], False
        landings = [event for event in program['profile']['contactEvents'] if event.get('role') == 'landing']
        if not landings:
            return None, True
        return self.block_of_box.get(tuple(landings[-1]['boxes'][0])), True

    def features(self, frame, program):
        block, airborne = self.support(program)
        node = self.node_of.get(block)
        jumps, ticks = self.distances(frame['goal']['block']).get(node, (math.nan, math.nan))
        return {'graphJumps': jumps, 'graphTicks': ticks, 'graphOut': len(self.out.get(node, [])) if node else math.nan,
                'airborne': airborne}


def build(label_dir):
    out = Path(label_dir)
    with open(out / 'dataset.jsonl', 'w') as handle:
        for path in sorted((out / 'runs').glob('*/*.json.gz')):
            with gzip.open(path, 'rt') as source:
                run = json.load(source)
            plan_path = out / 'plans' / path.parent.name / (path.name[:-len('.json.gz')] + '.json')
            graph = None
            if plan_path.exists():
                blocks = json.loads(case_path(run).read_text())['request']['blocks']
                graph = Graph(json.loads(plan_path.read_text()), blocks)
            starts = frame_starts(run)
            frames = {frame['id']: frame for frame in run['frames']}
            for row in labels.label_run(run):
                frame = frames[row['frame']]
                if row['kind'] == 'node':
                    program = frame['nodes'][row['id']]['program']
                else:
                    program = next(r['program'] for r in frame['records'] if r['id'] == row['id'])
                values = features(run, frame, starts[frame['id']], row, program)
                if graph:
                    values.update(graph.features(frame, program))
                record = {'set': path.parent.name, 'run': path.name[:-len('.json.gz')], **row, 'features': values}
                handle.write(json.dumps(record) + '\n')


if __name__ == '__main__':
    if sys.argv[1] == 'plans':
        plans(*sys.argv[2:])
    else:
        build(sys.argv[1])
