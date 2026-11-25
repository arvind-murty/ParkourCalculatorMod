import json
from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[2]


def native():
    from tools.native_cpp import load
    try:
        return load()
    except ImportError as error:
        raise unittest.SkipTest(str(error))


def canonical(value):
    return json.dumps(value, sort_keys=True, allow_nan=False).encode()


class GatePreparationTests(unittest.TestCase):
    """Native InteractionGate.prepare must return exactly what the Python gate prepares."""

    @classmethod
    def setUpClass(cls):
        cls.native = native()

    def test_real11_prefixes_prepare_like_the_python_gate(self):
        from tests.support.block_table import compiler, nodes, real11_inputs
        from parkour_solver.reachability.service import InteractionGate
        checked = 0
        with compiler() as java:
            for scene, roots in real11_inputs():
                gate = InteractionGate(scene, java, seconds=10)
                gate.native = None  # the Python oracle, whatever PKC_NATIVE_CORE says
                for node in nodes(scene, roots, gate):
                    if not node['profile']['duration']:
                        continue
                    expected = {k: v for k, v in gate.prepare(node).items() if k != 'key'}
                    self.assertEqual(canonical(self.native.gate_prepare(scene, node, False)), canonical(expected))
                    checked += 1
        self.assertGreater(checked, 0)

    def test_gate_with_the_native_core_screens_like_the_python_gate(self):
        import copy
        from tests.support.block_table import compiler, generated, nodes, real11_inputs
        from parkour_solver.reachability.service import InteractionGate
        same = lambda value: json.dumps(value, sort_keys=True)  # analyses hold infinities
        checked, proofs = 0, set()
        with compiler() as bridge:
            for scene, roots in real11_inputs():
                generator = InteractionGate(scene, bridge, seconds=10)
                generator.native = None
                python, native = InteractionGate(scene, bridge, seconds=10), InteractionGate(scene, bridge, seconds=10)
                python.native, native.native = None, self.native
                for node in nodes(scene, roots, generator):
                    for choice in (c for kind in generated(scene, node, generator, None) for c in kind):
                        self.assertEqual(same(native.sequence(dict(program=node), choice)),
                                         same(python.sequence(dict(program=node), choice)))
                    if not node['profile']['duration']:
                        continue
                    expected = python.required(node)
                    self.assertEqual(same(native.required(node)), same(expected))
                    proofs.add((expected or {}).get('reason'))
                    self.assertEqual(same(native.analyze(node)), same(python.analyze(node)))
                    a, b = copy.deepcopy(node), copy.deepcopy(node)
                    self.assertEqual(same(native.check_program(b)), same(python.check_program(a)))
                    self.assertEqual(same(b), same(a))  # a run-off's face selection lands on the program
                    checked += 1
                self.assertEqual(native.metrics, python.metrics)
        self.assertGreater(checked, 0)
        self.assertIn(None, proofs)

    def test_gate_with_the_native_core_prepares_like_the_python_gate(self):
        from tests.support.block_table import compiler, nodes, real11_inputs
        from parkour_solver.reachability.service import InteractionGate
        checked = 0
        with compiler() as java:
            for scene, roots in real11_inputs():
                python, native = InteractionGate(scene, java, seconds=10), InteractionGate(scene, java, seconds=10)
                python.native, native.native = None, self.native
                for node in nodes(scene, roots, python):
                    if not node['profile']['duration']:
                        continue
                    for complete in (False, True):
                        try:
                            expected = canonical(python.prepare(node, require_complete=complete))
                        except ValueError as error:
                            with self.assertRaisesRegex(ValueError, re.escape(str(error))):
                                native.prepare(node, require_complete=complete)
                            continue
                        self.assertEqual(canonical(native.prepare(node, require_complete=complete)), expected)
                        checked += 1
        self.assertGreater(checked, 0)

    def test_complete_routes_and_python_errors_carry_over(self):
        from tests.support.block_table import real11_inputs
        from parkour_solver.reachability.service import InteractionGate
        scene, roots = real11_inputs()[1]
        prefix = roots[0]
        with self.assertRaisesRegex(ValueError, 'An open prefix is not a completed goal route'):
            InteractionGate(scene, None).prepare(prefix, require_complete=True)
        with self.assertRaisesRegex(ValueError, 'An open prefix is not a completed goal route'):
            self.native.gate_prepare(scene, prefix, True)
        empty = dict(prefix, profile=dict(prefix['profile'], duration=0))
        with self.assertRaisesRegex(ValueError, 'An empty prefix is not a complete movement route'):
            self.native.gate_prepare(scene, empty, False)


if __name__ == '__main__':
    unittest.main()
