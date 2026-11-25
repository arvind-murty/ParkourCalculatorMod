"""Record the Python oracle's outputs as golden files for the C++ tests, while Python lives (docs/TESTING.md).

Each set runs the Python implementation and the native core on the same inputs, as tests/integration/test_native_core
did, fails on the first difference, and only then writes tests/golden/native_core/<set>.json.gz. The `java` set records
the Java bridge's replies instead (tests/golden/java/bridge.json.gz). Golden files are canonical JSON; a non-finite float
is written as {"$float": "inf" | "-inf" | "nan"}. Fuzz inputs come from `splitmix`, which native/cpp/tests/support
reimplements, so only the outputs are stored.
"""
import argparse
import copy
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

from tools.paths import STANDALONE_ROOT

OUTPUT = STANDALONE_ROOT / 'tests/golden'
MASK = (1 << 64) - 1


def splitmix(seed):
    """splitmix64 from `seed`: an endless stream of 64-bit integers."""
    state = seed & MASK
    while True:
        state = (state + 0x9E3779B97F4A7C15) & MASK
        z = state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
        yield z ^ (z >> 31)


def encoded(value):
    if isinstance(value, float) and not math.isfinite(value):
        return {'$float': 'nan' if math.isnan(value) else 'inf' if value > 0 else '-inf'}
    if isinstance(value, dict):
        return {k: encoded(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [encoded(v) for v in value]
    return value


def canonical(value):
    return json.dumps(value, sort_keys=True)


def check(name, expected, actual):
    if canonical(expected) != canonical(actual):
        raise SystemExit(f'{name}: the native core differs from the Python oracle')


def native():
    from tools.native_cpp import load
    return load()


def fuzz_texts(stream, count):
    texts = []
    for _ in range(count):
        chars = []
        for _ in range(next(stream) % 12):
            low, high = ((0, 0x80), (0x80, 0xd800), (0xe000, 0x110000))[next(stream) % 3]
            chars.append(chr(low + next(stream) % (high - low)))
        texts.append(''.join(chars))
    return texts


def canonical_set(module):
    from parkour_solver.canonical import digest
    edge = [None, True, False, 0, -1, 2**63-1, -2**63, 0.0, -0.0, 1.0, 5e-324, 1e16, 1e15, 0.0001, 1e-05, 123456.0, 0.1,
            1/3, 2.0**63, -1093.2381026602418, '', 'a"b\\c', '\n\r\t\b\f\x00\x1f\x7f', 'é', '😀', [], {}, [1, 2.0],
            {'b': [1, 1.0], 'a': {'é': -0.0, 'A': None}, '': {}}]
    out = dict(edge=[], floats=[], texts=[], sha256=[], real11={})
    for value in edge:
        text = json.dumps(value, sort_keys=True, allow_nan=False)
        check('canonical edge', [text, digest(value)], [module.canonical_json(value).decode(), module.digest(value)])
        out['edge'].append([value, text, digest(value)])
    stream = splitmix(20261120)
    for _ in range(20000):
        x = struct.unpack('<d', struct.pack('<Q', next(stream)))[0]
        if math.isfinite(x):
            check('float repr', repr(x), module.float_repr(x))
            out['floats'].append(repr(x))
    for text in fuzz_texts(stream, 2000):
        expected = json.dumps(text, sort_keys=True, allow_nan=False)
        check('text', expected, module.canonical_json(text).decode())
        out['texts'].append(expected)
    for _ in range(2000):
        data = bytes(next(stream) & 0xff for _ in range(next(stream) % 300))
        check('sha256', hashlib.sha256(data).hexdigest(), module.sha256_hex(data))
        out['sha256'].append(hashlib.sha256(data).hexdigest())

    def walk(value):
        yield value
        for child in value.values() if isinstance(value, dict) else value if isinstance(value, list) else ():
            yield from walk(child)
    for path in sorted((STANDALONE_ROOT / 'cases/real11').glob('*.json')):
        digests = [digest(v) for v in walk(json.loads(path.read_text()))]
        check(path.name, digests, [module.digest(v) for v in walk(json.loads(path.read_text()))])
        out['real11'][path.name] = digests
    return out


def real11_corpus():
    """Per Real11 input scene: the scene and its nodes, each with its generated choices (tests/support/block_table)."""
    from parkour_solver.reachability.service import InteractionGate
    from tests.support.block_table import compiler, generated, nodes, real11_inputs
    corpus = []
    with compiler() as bridge:
        for scene, roots in real11_inputs():
            gate = InteractionGate(scene, bridge, seconds=10)
            gate.native = None
            corpus.append(dict(scene=scene, nodes=[dict(program=node, choices=[c for kind in generated(scene, node, gate, None)
                                                                                for c in kind])
                                                   for node in nodes(scene, roots, gate)]))
    return corpus


def programs_set(module, corpus):
    from parkour_solver.movement.program import append_choice, empty_program, program_physics_key
    out = dict(programs=[], choices=[], appends=[])
    for entry in corpus:
        for node in entry['nodes']:
            program = node['program']
            check('program round trip', program, module.round_trip_program(program))
            out['programs'].append(program)
            parent = module.program(program)
            for choice in node['choices']:
                check('choice round trip', choice, module.round_trip_choice(choice))
                out['choices'].append(choice)
                expected, child = append_choice(program, choice), parent.append_choice(choice)
                row = dict(program=program, choice=choice, child=expected)
                if expected is not None:
                    check('append', expected, child.to_python())
                    row.update(physicsKey=program_physics_key(expected), parentTicks=program['profile']['duration'])
                    check('physics key', row['physicsKey'], child.physics_key())
                elif child is not None:
                    raise SystemExit('append: the native core built a child Python rejects')
                out['appends'].append(row)
    out['ladder'] = ladder_appends(module)
    program = empty_program(dict(position=[1, 64, 1], velocity=[0, 0., 0]), threshold=0)
    program.update(decisionNode='n1', comparisonCacheToken=[3, 'x'])
    check('number kinds', program, module.round_trip_program(program))
    out['numberKinds'] = program
    out['rejectBase'] = empty_program(dict(position=[1, 64, 1], velocity=[0, 0., 0]), threshold=0.)
    out['dfsStates'] = dfs_states(module)
    return out


def ladder_appends(module):
    from parkour_solver.movement.ladder.generation import ladder_event_choice
    from parkour_solver.movement.program import append_choice, empty_program
    from tests.support.archived_events import current_events
    from tests.support.paths import AUTONOMY_DATA
    evidence = current_events(json.loads(
        (AUTONOMY_DATA/'experiments/contact-combinations/appended-ladder-ceiling.json').read_text()))
    program, cut = empty_program(evidence['route']['initial']), 0
    steps = dict(initial=program, steps=[])
    for event in evidence['route']['ladderEvents']:
        event = dict(event, schedule=dict(event['schedule'], contactEvents=[
            c for c in evidence['route']['contactEvents'] if cut <= c['offset'] < event['schedule']['exitState']]))
        choice = ladder_event_choice(event, start=cut)
        child = module.program(program).append_choice(choice)
        program = append_choice(program, choice)
        check('ladder append', program, child.to_python())
        steps['steps'].append(dict(choice=choice, program=program))
        cut = program['profile']['duration']
    return steps


def dfs_states(module):
    from parkour_solver.bridge.python_compiler import PythonCompiler
    from parkour_solver.search.domain import InitialJumpDomain
    from parkour_solver.search.engine import find_checkpoint_route
    from tests.support.checkpoint_guidance import flat_scene
    states = []

    def progress(state):
        dfs = state['dfs']
        states.append(json.loads(json.dumps(dfs.to_python() if hasattr(dfs, 'to_python') else dfs)))
    progress.begin_repair = lambda state, program, extra_targets=(): progress(state)
    progress.repair_progress = progress
    scene = flat_scene()
    scene['movementSearch'].update(maxInputs=28, maxPrefixes=64)
    with PythonCompiler() as compiler:
        find_checkpoint_route(scene, compiler, anchor_search={}, seconds=8, max_solver_calls=20,
                              program_filter=InitialJumpDomain([0], max_inputs=28),
                              python_executable=os.environ['PKC_IPOPT_PYTHON'], on_progress=progress)
    for state in states:
        check('dfs state round trip', state, module.round_trip_dfs_state(state))
    return states


def gate_set(module, corpus):
    from parkour_solver.reachability.service import InteractionGate
    from tests.support.block_table import compiler
    out = dict(scenes=[])
    with compiler() as bridge:
        for entry in corpus:
            scene = entry['scene']
            # Screening and preparing on separate gates, as the tests did: the metrics count the screening calls.
            python, native_gate = InteractionGate(scene, bridge, seconds=10), InteractionGate(scene, bridge, seconds=10)
            python.native, native_gate.native = None, module
            python_prep, native_prep = InteractionGate(scene, bridge, seconds=10), InteractionGate(scene, bridge, seconds=10)
            python_prep.native, native_prep.native = None, module
            rows = []
            for node in entry['nodes']:
                program = node['program']
                row = dict(program=program, choices=node['choices'], sequences=[])
                for choice in node['choices']:
                    row['sequences'].append(python.sequence(dict(program=program), choice))
                    check('gate sequence', row['sequences'][-1], native_gate.sequence(dict(program=program), choice))
                if program['profile']['duration']:
                    row['build'] = {k: v for k, v in python_prep.prepare(program).items() if k != 'key'}
                    check('gate build', row['build'], module.gate_prepare(scene, program, False))
                    row['required'] = python.required(program)
                    check('gate required', row['required'], native_gate.required(program))
                    row['analysis'] = python.analyze(program)
                    check('gate analysis', row['analysis'], native_gate.analyze(program))
                    checked, native_checked = copy.deepcopy(program), copy.deepcopy(program)
                    row['check'] = python.check_program(checked)
                    check('gate check', row['check'], native_gate.check_program(native_checked))
                    check('gate checked program', checked, native_checked)
                    row['checkedProgram'] = checked
                    row['prepared'] = []
                    for complete in (False, True):
                        try:
                            result = dict(complete=complete, result=python_prep.prepare(program, require_complete=complete))
                        except ValueError as error:
                            result = dict(complete=complete, error=str(error))
                        try:
                            actual = dict(complete=complete, result=native_prep.prepare(program, require_complete=complete))
                        except ValueError as error:
                            actual = dict(complete=complete, error=str(error))
                        check('gate prepare', result, actual)
                        row['prepared'].append(result)
                rows.append(row)
            check('gate metrics', python.metrics, native_gate.metrics)
            out['scenes'].append(dict(scene=scene, nodes=rows, metrics=python.metrics))
    return out


def coefficients_set(module):
    from parkour_solver.bridge.compiler import coefficient_request
    from parkour_solver.bridge.python_compiler import PythonCompiler
    from parkour_solver.physics.vertical import f32
    import random
    from tests.support.coefficient_requests import shared_request
    requests = []
    rng = random.Random(7)
    for _ in range(400):
        n = rng.choice([1, 2, 3, 11, 12, 40, 601])
        inputs = dict(sprint=rng.random() < .7, force45=rng.random() < .5)
        if rng.random() < .8:
            inputs['incomingSprint'] = rng.random() < .5
        requests.append(coefficient_request(dict(sharedMovement=True, inputs=inputs), shared_request(rng, n)))
    rng = random.Random(3)
    bits = struct.unpack('<I', struct.pack('<f', f32(.98)))[0]
    forwards = [f32(.98) - 1e-7, f32(.98) + 1e-7, .98, 1, True, 'x', math.nan]
    forwards += [struct.unpack('<f', struct.pack('<I', b))[0] for b in range(bits - 3, bits + 4)]
    for forward in forwards:
        for strafe in (0., -0., 0, False, .1):
            n = rng.choice([1, 5, 30])
            requests.append(dict(grounded=[rng.random() < .5 for _ in range(n)], jump=[rng.random() < .4 for _ in range(n)],
                                 inputs=dict(forward=forward, strafe=strafe, sprint=rng.random() < .7,
                                             incomingSprint=rng.random() < .5, force45=rng.random() < .5)))
    base = dict(sharedMovement=True, grounded=[True, False], jump=[True, False], inputs=dict(sprint=True),
                contacts=[], vertical=dict(profile='minecraft-1.8.9', onGround=True, previousHorizontalCollision=False))
    for change in [dict(grounded=[], jump=[]), dict(jump=[True]), dict(grounded=None), dict(inputs=[]),
                   dict(grounded=[1, 0]), dict(inputs=dict(sprint=1)), dict(inputs=dict(incomingSprint=None)),
                   dict(contacts=[dict(axis=0, state=3)]), dict(contacts=[dict(axis=2, state=True)]),
                   dict(contacts=[dict(axis=1.0, state=9)]), dict(contacts=None), dict(sneak=[True]),
                   dict(sneak=[True, 'no']), dict(ladderTicks=[False]), dict(vertical=dict(base['vertical'], onGround=False)),
                   dict(vertical=dict(base['vertical'], profile='other')), dict(vertical=dict(profile='minecraft-1.8.9')),
                   dict(vertical=dict(base['vertical'], onGround=1)), dict(sharedMovement=0)]:
        requests.append(dict(base, **change))
    rows = []
    with PythonCompiler() as python:
        for request in requests:
            try:
                expected = dict(reply=python._exchange(request, 30))
            except ValueError as error:
                expected = dict(error=str(error))
            try:
                actual = dict(reply=module.compile_coefficients(request))
            except ValueError as error:
                actual = dict(error=str(error))
            check('coefficients', expected, actual)
            rows.append(dict(request=request, **expected))
    return dict(requests=rows)


def envelopes_set(module, corpus):
    from parkour_solver.reachability.intervals import reachable_envelopes
    from parkour_solver.reachability.service import InteractionGate
    from tests.support.block_table import compiler
    rows = []

    def record(problem, y, parent_ticks=None):
        expected = {k: v for k, v in reachable_envelopes(problem, y, parent_ticks=parent_ticks).items() if k != 'model'}
        check('envelopes', expected, module.reachable_envelopes(problem, y, parent_ticks))
        rows.append(dict(problem=problem, y=y, parentTicks=parent_ticks, expected=expected))
    with compiler() as bridge:
        for entry in corpus:
            gate = InteractionGate(entry['scene'], bridge, seconds=10)
            gate.native = None
            for node in entry['nodes']:
                program = node['program']
                analysis = gate.analyze(program) if program['profile']['duration'] else None
                if analysis is None:
                    continue
                model, y, ticks = analysis['model'], analysis['y'], analysis['model']['ticks']
                for parent_ticks in (None, ticks // 2, ticks - 1):
                    record(model, y, parent_ticks)
                record(model, None)
                p, v = model['position'], model['velocity']
                record(dict(model, initialIntervals=[[c - .25 for c in p], [c + .25 for c in p],
                                                     [c - .1 for c in v], [c + .1 for c in v]]), y)
                record(dict(model, walls=model['walls'] + [dict(mode='X', cmp='GE', rhs=p[0] + 50., t1=1),
                                                           dict(mode='X', cmp='LE', rhs=p[0] - 50., t1=1)]), y)
    return dict(cases=rows)


def transfers_set(module):
    from parkour_solver.bridge.python_compiler import PythonCompiler
    from parkour_solver.reachability.service import InteractionGate
    from parkour_solver.scene.normalize import prepare_scene
    from parkour_solver.search.bounds.flight import transfer_bounds
    from parkour_solver.spatial.anchor_guides import build_guides
    from tests.support.archived_events import current_events
    from tests.support.checkpoint_guidance import transfer_ceiling_scene
    from tests.support.paths import REGRESSION_FIXTURES
    cases = []
    for x in (0., 15.):
        scene, guides = transfer_ceiling_scene(x)
        cases.append((scene, guides, dict(storedSpeedNorm=.4, movementAfterSupportCheck=.8)))
    data = current_events(json.loads(gzip.decompress((REGRESSION_FIXTURES/'anchor-contexts.json.gz').read_bytes())))
    scene = prepare_scene(data['request'])
    scene['movementSearch']['types'] = ['normal', 'ceiling', 'stepping']
    cases.append((scene, build_guides(data['domain'], data['policy']), data['motion']))
    rows = []
    for scene, guides, motion in cases:
        with PythonCompiler() as compiler:
            expected = json.loads(json.dumps(transfer_bounds(scene, guides, motion, InteractionGate(scene, compiler))))
        check('transfer bounds', expected, module.transfer_bounds(scene, guides, motion))
        rows.append(dict(scene=scene, guides=guides, motion=motion, expected=expected))
    return dict(cases=rows)


DIGESTED = 64 * 1024  # a result field whose canonical JSON is larger is stored as {"$digest": ...}


def report_golden(report):
    """A report as stored: wall-clock fields dropped, each large result field (the search state, the attempts and
    windows) as its digest, so a re-record stays small and a mismatch still names the field."""
    from parkour_solver.canonical import digest
    from tests.support.checkpoint_guidance import timeless
    result = {k: {'$digest': digest(v)} if len(json.dumps(v, sort_keys=True, allow_nan=False)) > DIGESTED else v
              for k, v in timeless(report['result']).items()}
    return dict(result=result, validation=timeless(report['validation']))


def solve_set(module):
    from parkour_solver.io.checkpoint_store import read_report
    build = Path(module.__file__).parent
    case = STANDALONE_ROOT / 'cases/real11/physical-anchors.json'
    fixture = json.loads(case.read_text())

    def solve(cli, *arguments):
        if cli == 'native':
            command, env = [str(build/'pkc_solve')], dict(PATH='/usr/bin:/bin')
        else:
            command = [sys.executable, '-B', '-m', 'parkour_solver.cli.solve']
            env = dict(os.environ, PKC_NATIVE_CORE=str(build), PYTHONPATH=f'{STANDALONE_ROOT/"src"}:{STANDALONE_ROOT}')
        completed = subprocess.run([*command, *map(str, arguments)], env=env, capture_output=True, text=True)
        if completed.returncode:
            raise SystemExit(f'{cli} solve failed: {completed.stderr[-2000:]}')
    out = dict(reports={})
    with tempfile.TemporaryDirectory() as directory:
        directory = Path(directory)
        for work_only in (False, True):
            path = directory/f'case-{work_only}.json'
            path.write_text(json.dumps(dict(fixture, settings=dict(fixture['settings'], work_only=work_only))))
            reports = {}
            for cli in ('native', 'python'):
                solve(cli, '--input', path, '--output', directory/f'{cli}.json.gz')
                reports[cli] = report_golden(read_report(directory/f'{cli}.json.gz'))
            check(f'solve work_only={work_only}', reports['python'], reports['native'])
            out['reports']['workOnly' if work_only else 'timed'] = reports['python']
        cut = directory/'cut.json'
        cut.write_text(json.dumps(dict(fixture, settings=dict(fixture['settings'], max_solver_calls=10))))
        resumed = {}
        for cli in ('native', 'python'):
            solve(cli, '--input', cut, '--output', directory/f'{cli}-cut.json.gz', '--save-progress')
            solve(cli, '--input', case, '--output', directory/f'{cli}-resumed.json.gz', '--resume', directory/f'{cli}-cut.json.gz')
            resumed[cli] = report_golden(read_report(directory/f'{cli}-resumed.json.gz'))
        check('resume', resumed['python'], resumed['native'])
        out['reports']['resumed'] = resumed['python']
    return out


def ipopt_set(module):
    from tests.support.checkpoint_guidance import timeless
    from tests.support.paths import NUMERICAL_DATA
    build = Path(module.__file__).parent
    data = NUMERICAL_DATA/'fixtures'
    out = dict(runs={})
    with tempfile.TemporaryDirectory() as directory:
        directory = Path(directory)
        ladder = ['--input', data/'real11-200.json.gz', '--seconds', '10',
                  '--ladder-capture', data/'real11-ladder-evidence.json.gz']

        def solve(cli, output, *arguments):
            if cli == 'native':
                command, env = [str(build/'pkc_ipopt')], dict(PATH='/usr/bin:/bin')
            else:
                command = [sys.executable, '-B', '-m', 'parkour_solver.cli.numerical', '--python', os.environ['PKC_IPOPT_PYTHON']]
                env = {k: v for k, v in os.environ.items() if k != 'PKC_NATIVE_CORE'}
                env['PYTHONPATH'] = f'{STANDALONE_ROOT/"src"}:{STANDALONE_ROOT}'
            completed = subprocess.run([*command, *map(str, arguments), '--output', str(output)], env=env,
                                       capture_output=True, text=True)
            return dict(code=completed.returncode, stdout=json.loads(completed.stdout), output=timeless(json.loads(output.read_text())))
        for name, arguments in (('ladder', ladder),
                                ('warm', [*ladder, '--feasibility-only', '--initial-solution', directory/'ladder-python.json']),
                                ('misuse', ['--input', data/'real11-200.json.gz', '--capture-start', '3'])):
            native_run = solve('native', directory/f'{name}-native.json', *arguments)
            python_run = solve('python', directory/f'{name}-python.json', *arguments)
            check(f'ipopt {name}', python_run, native_run)
            out['runs'][name] = python_run
        out['initialSolution'] = json.loads((directory/'ladder-python.json').read_text())
    return out


def java_set(module):
    """Every Java bridge exchange of a gate run (tools/native-suite.json) under PKC_RUN_TICKS_COMPILER, once per
    canonical request, after checking that the Python bridge and the native core reply the same."""
    import unittest
    from parkour_solver.bridge.compiler import JavaCompiler
    from parkour_solver.bridge.python_compiler import PythonCompiler
    if not os.environ.get('PKC_RUN_TICKS_COMPILER') or os.environ.get('PKC_NATIVE_CORE'):
        raise SystemExit('java: set PKC_RUN_TICKS_COMPILER and unset PKC_NATIVE_CORE (the gate in Python mode)')
    exchanges = {}
    exchange = JavaCompiler._exchange

    def recorded(self, message, seconds):
        request = json.loads(json.dumps(message))
        try:
            outcome = dict(reply=exchange(self, message, seconds))
        except ValueError as error:
            outcome = dict(error=str(error))
        row, key = dict(request=request, **json.loads(json.dumps(outcome))), canonical(request)
        if canonical(exchanges.setdefault(key, row)) != canonical(row):
            raise SystemExit(f'java: two replies to one request: {key[:2000]}')
        if 'error' in outcome:
            raise ValueError(outcome['error'])
        return outcome['reply']
    modules = json.loads((STANDALONE_ROOT/'tools/native-suite.json').read_text())['modules']
    JavaCompiler._exchange = recorded
    try:
        result = unittest.TextTestRunner(stream=sys.stderr, verbosity=1).run(
            unittest.defaultTestLoader.loadTestsFromNames(modules))
    finally:
        JavaCompiler._exchange = exchange
    if not result.wasSuccessful() or result.skipped:
        raise SystemExit(f'java: the gate run did not pass ({len(result.failures)} failures, {len(result.errors)} errors, '
                         f'{len(result.skipped)} skips)')

    def native_reply(request):
        action = request.get('action')
        if action == 'sceneCheck':
            return module.check_scene(request, None)
        if action in ('footprints', 'standingFootprints'):
            return dict(footprints=module.route_footprints(request['blocks'], action == 'standingFootprints'),
                        geometryModel='ConstraintDeriver.deriveFootprint:legacy')
        return module.compile_coefficients(request)
    python = PythonCompiler()
    python.native = None
    out_of_domain = 0
    for row in exchanges.values():
        request, actual = row['request'], {}
        for name, reply in (('Python bridge', lambda r: python._exchange(r, 30)), ('native core', native_reply)):
            try:
                actual[name] = dict(reply=reply(copy.deepcopy(request)))
            except ValueError as error:
                actual[name] = dict(error=str(error))
        # The table generator probes forwards up to the float32 bits just beyond f32(.98) +- 1e-7, which Java answers
        # but the bridge's consumers refuse by contract (physics/coefficients.py, native coefficients.cpp).
        if 'reply' in row and out_of_domain_forward(request) and all(
                outcome == dict(error=OUT_OF_DOMAIN_FORWARD) for outcome in actual.values()):
            row.update(outOfDomainForward=True, nativeError=OUT_OF_DOMAIN_FORWARD)
            out_of_domain += 1
            continue
        if 'reply' in row:
            expected = dict(reply=row['reply'])
        elif row['error'] in JAVA_ONLY_ERRORS:
            row['nativeError'] = JAVA_ONLY_ERRORS[row['error']]
            expected = dict(error=row['nativeError'])
        elif row['error'].startswith(JAVA_ARGUMENT_ERROR):
            expected = dict(error=row['error'][len(JAVA_ARGUMENT_ERROR):])
        else:
            raise SystemExit(f'java: an error without a shared text: {row["error"]}: {canonical(request)[:2000]}')
        for name, outcome in actual.items():
            if canonical(outcome) != canonical(expected):
                raise SystemExit(f'java: the {name} differs from Java: request {canonical(request)[:2000]}\n'
                                 f'java {canonical(expected)[:2000]}\n{name} {canonical(outcome)[:2000]}')
    return dict(exchanges=list(exchanges.values()), outOfDomainForwards=out_of_domain)


OUT_OF_DOMAIN_FORWARD = 'Legacy coefficients cover forward movement without strafe'
JAVA_ARGUMENT_ERROR = 'java.lang.IllegalArgumentException: '
# test_python_compiler's invalid 'empty' and 'short_sneak' shared requests: Java fails at a later check than the Python
# bridge and the native core, which share their own text.
JAVA_ONLY_ERRORS = {
    'java.lang.IllegalArgumentException: Compiled span outside TAS rows': 'Invalid movement schedule',
    'java.lang.ArrayIndexOutOfBoundsException: Index 1 out of bounds for length 1':
        'sneak is shorter than the movement schedule',
}


def out_of_domain_forward(request):
    from parkour_solver.physics import _coefficient_tables as tables
    inputs = request.get('inputs')
    forward = inputs.get('forward') if isinstance(inputs, dict) else None
    return ('action' not in request and isinstance(forward, (int, float)) and not isinstance(forward, bool)
            and inputs.get('strafe', 0.) == 0 and abs(forward - tables.LEGACY_FORWARD) > tables.LEGACY_FORWARD_TOLERANCE)


SETS = ('canonical', 'programs', 'gate', 'coefficients', 'envelopes', 'transfers', 'solve', 'ipopt', 'java')
PATHS = dict(java='java/bridge')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sets', nargs='*', choices=SETS, help='default: every set')
    parser.add_argument('--output', type=Path, default=OUTPUT, help='golden root (default: tests/golden)')
    args = parser.parse_args()
    module = native()
    from parkour_solver.io.provenance import source_revision
    corpus = None
    for name in args.sets or SETS:
        if name in ('programs', 'gate', 'envelopes') and corpus is None:
            corpus = real11_corpus()
        build = globals()[f'{name}_set']
        value = build(module, corpus) if name in ('programs', 'gate', 'envelopes') else build(module)
        text = json.dumps(dict(sourceRevision=source_revision(), recorder=f'python -m tools.goldens {name}',
                               golden=encoded(value)), sort_keys=True, allow_nan=False, separators=(',', ':'))
        path = args.output / f'{PATHS.get(name, "native_core/" + name)}.json.gz'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(gzip.compress(text.encode(), mtime=0))
        print(json.dumps(dict(set=name, bytes=path.stat().st_size)), flush=True)


if __name__ == '__main__':
    main()
