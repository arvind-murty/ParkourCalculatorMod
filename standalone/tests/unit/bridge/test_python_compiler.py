import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

from parkour_solver.bridge.compiler import JavaCompiler, open_compiler
from parkour_solver.bridge.python_compiler import PythonCompiler

CONFIG = os.environ.get('PKC_RUN_TICKS_COMPILER')


@unittest.skipUnless(CONFIG, 'Set PKC_RUN_TICKS_COMPILER for the Java oracle')
class JavaOracleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.java = JavaCompiler(json.loads(Path(CONFIG).read_text()))

    @classmethod
    def tearDownClass(cls):
        cls.java.close()

    def test_generated_tables_match_a_fresh_generation(self):
        from tools.generate_coefficient_tables import render
        for path, text in render(self.java).items():
            with self.subTest(path=path.name):
                self.assertEqual(path.read_text(), text)

class PythonBridgeTests(unittest.TestCase):
    def test_explicit_descriptor_overrides_the_environment_and_absence_selects_python(self):
        with tempfile.TemporaryDirectory() as directory:
            explicit, configured = Path(directory) / 'explicit.json', Path(directory) / 'configured.json'
            explicit.write_text(json.dumps(dict(command=[sys.executable, '-c', 'pass', 'explicit'])))
            configured.write_text(json.dumps(dict(command=[sys.executable, '-c', 'pass', 'configured'])))
            with mock.patch.dict(os.environ, {'PKC_RUN_TICKS_COMPILER': str(configured)}):
                with open_compiler(explicit) as compiler:
                    self.assertEqual(compiler.command[-1], 'explicit')
                with open_compiler() as compiler:
                    self.assertEqual(compiler.command[-1], 'configured')
            with mock.patch.dict(os.environ, {}, clear=True):
                with open_compiler() as compiler:
                    self.assertIsInstance(compiler, PythonCompiler)
                    self.assertEqual(compiler.provenance()['bridge'], 'python')


if __name__ == '__main__':
    unittest.main()
