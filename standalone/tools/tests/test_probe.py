"""A probe runs the solver as it is beside a changed copy, and refuses what would make its result mean something else."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from tools import probe

SOURCE = 'src/sha256.cpp'
FULL_BLOCKS = 'i < full'
# One digest of 64 bytes, so the loop over full blocks runs once.
PROGRAM = '''#include <cstdio>
#include "pkc/canonical.hpp"
int main(int, char** argv) { std::printf("%s %d\\n", argv[1], pkc::sha256(std::string(64, 'a'))[0]); }
'''


class ProbeTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name) / 'try'
        patch = mock.patch.object(probe, 'PROBES', Path(folder.name))
        patch.start()
        self.addCleanup(patch.stop)

    def said(self, act, **arguments):
        out = io.StringIO()
        with redirect_stdout(out):
            result = act(SimpleNamespace(name='try', **arguments))
        return result, out.getvalue()

    def edit(self, old, new):
        copy = self.folder / 'changed' / SOURCE
        text = copy.read_text()
        self.assertEqual(1, text.count(old))
        copy.write_text(text.replace(old, new))

    def test_a_name_is_used_once(self):
        self.said(probe.start, change=[])
        with self.assertRaisesRegex(SystemExit, 'take another name'):
            self.said(probe.start, change=[])

    def test_only_sources_can_be_changed(self):
        for path in ('include/pkc/canonical.hpp', 'src/none.cpp', 'tests/canonical_test.cpp'):
            with self.assertRaisesRegex(SystemExit, 'name a .cpp file'):
                self.said(probe.start, change=[path])
        self.assertFalse(self.folder.exists())

    def test_a_copy_has_to_differ_from_a_source_that_stayed(self):
        self.said(probe.start, change=[SOURCE])
        with self.assertRaisesRegex(SystemExit, 'not changed yet'):
            probe.changed_sources(self.folder)
        self.edit(FULL_BLOCKS, 'i < 0 * full')
        self.assertEqual([SOURCE], probe.changed_sources(self.folder))
        self.assertIn('+    for (std::size_t i = 0; i < 0 * full', (self.folder / 'changes.diff').read_text())
        record = self.folder / 'probe.json'
        record.write_text(record.read_text().replace(probe.digest(probe.NATIVE / SOURCE), 'older'))
        with self.assertRaisesRegex(SystemExit, 'changed in the tree'):
            probe.changed_sources(self.folder)

    def test_what_follows_two_dashes_goes_to_the_program(self):
        with mock.patch.object(probe, 'run') as run:
            probe.main(['run', 'try', '--seconds', '5', '--', '--gtest_filter=A.B', 'quick'])
            probe.main(['run', 'try'])
        first, second = [call.args[0] for call in run.call_args_list]
        self.assertEqual((5, ['--gtest_filter=A.B', 'quick']), (first.seconds, first.arguments))
        self.assertEqual([], second.arguments)

    def test_a_program_is_stopped_with_all_it_started(self):
        self.folder.mkdir()
        output, left = self.folder / 'out.txt', self.folder / 'left'
        script = f'import subprocess, time; subprocess.Popen(["sh", "-c", "sleep 2; touch {left}"]); print("on", flush=True); time.sleep(60)'
        with redirect_stdout(io.StringIO()) as out:
            self.assertIsNone(probe.run_program(Path(sys.executable), ['-c', script], 1, output))
        self.assertIn('stopped after 1 s, unfinished, which proves nothing', out.getvalue())
        self.assertEqual('on\n', output.read_text())
        probe.time.sleep(1.5)
        self.assertFalse(left.exists())

    @unittest.skipUnless((probe.BUILD / 'libpkc_core.a').exists(), 'needs the release build')
    def test_both_solvers_run_and_the_lines_reached_are_counted(self):
        self.said(probe.start, change=[SOURCE])
        self.edit(FULL_BLOCKS, 'i < 0 * full')
        (self.folder / 'probe.cpp').write_text(PROGRAM)
        line = next(i for i, text in enumerate((probe.NATIVE / SOURCE).read_text().splitlines(), 1) if FULL_BLOCKS in text)
        codes, said = self.said(probe.run, test=[], reach=f'{SOURCE}:{line}-{line}', seconds=20, arguments=['digest'])
        self.assertEqual({'as-is': 0, 'changed': 0}, codes)
        right, wrong = [(self.folder / f'{name}.txt').read_text() for name in ('as-is', 'changed')]
        self.assertEqual('digest 255\n', right)  # ffe054fe7ae0cb6d..., the digest of 64 times 'a'
        self.assertNotEqual(right, wrong)
        self.assertRegex(said, r'True: 1, False: 1')


if __name__ == '__main__':
    unittest.main()
