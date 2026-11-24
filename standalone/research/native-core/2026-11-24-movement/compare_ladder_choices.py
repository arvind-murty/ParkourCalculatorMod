"""Python vs native ladder_choices (both kinds, one shared pool cache per side) on every movement fixture scene with
climbable cells, from the scene's initial state: choices and generation records."""
import glob, json, sys, time
sys.path.insert(0, sys.argv[1])
import _pkc_native as n
from parkour_solver.scene.normalize import prepare_scene
from parkour_solver.movement.program import empty_program
from parkour_solver.movement.ladder.generation import ladder_choices
for path in sorted(glob.glob(sys.argv[2] + '/*.json')):
    fixture = json.load(open(path))
    if 'climbableCells' not in fixture:
        continue
    name = path.split('/')[-1]
    try:
        scene = prepare_scene(fixture)
    except Exception as error:
        print(name, 'scene error', error, flush=True)
        continue
    base = dict(mode='open', scene=scene, program=empty_program(scene['initial'], threshold=0.), maxInputs=40)
    python_context, pools, records = dict(base), n.LadderPools(), []
    for kind in ('ladder_climb', 'ladder_fall'):
        t = time.monotonic()
        try:
            expected = list(ladder_choices(python_context, kind))
        except Exception as error:
            expected = ('error', repr(error))
        tp = time.monotonic() - t
        t = time.monotonic()
        try:
            actual, new = n.ladder_choices(kind, dict(base), pools)
            records.extend(new)
        except Exception as error:
            actual = ('error', repr(error))
        tn = time.monotonic() - t
        same = json.dumps(expected) == json.dumps(actual)
        print(name, kind, 'choices', len(expected) if isinstance(expected, list) else expected,
              'equal' if same else 'DIFF', round(tp, 2), round(tn, 2), flush=True)
    print(name, 'records', 'equal' if json.dumps(python_context.get('generationRecords', [])) == json.dumps(records) else 'DIFF',
          len(records), flush=True)
