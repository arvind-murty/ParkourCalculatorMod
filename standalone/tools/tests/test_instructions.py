from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from tools.profiling import instructions

PAGE = f"""# Page

{instructions.HEAD}
{instructions.LINE}
| `b.json` | none | 7 | 1,000 | 2.000 | abc |

After it.
"""


class LedgerTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.cases, self.page = Path(folder.name).resolve()/'cases', Path(folder.name)/'page.md'
        self.cases.mkdir()
        self.page.write_text(PAGE)
        for name, anchors in (('a', ['x']), ('b', [])):
            (self.cases/f'{name}.json').write_text(json.dumps(dict(request={}, anchorSearch=dict(anchors=anchors))))
        (self.cases/'notes.json').write_text('{}')
        for name, value in (('CASES', self.cases), ('LEDGER', self.page), ('revision', lambda: 'def')):
            patch = mock.patch.object(instructions, name, value)
            patch.start()
            self.addCleanup(patch.stop)

    def run_with(self, measured, *args):
        with mock.patch.object(instructions, 'measure', side_effect=measured) as measure, redirect_stdout(io.StringIO()) as out:
            instructions.main(list(args))
        return measure, out.getvalue()

    def test_what_changed_is_said_and_the_page_stays(self):
        _, said = self.run_with([(9, 50, 10**9), (6, 1000, 2_100_000_000)])
        self.assertIn('a.json: 9 ticks, 50 solves, 1.000 billion instructions (not in the ledger)', said)
        self.assertIn('b.json: 6 ticks, 1,000 solves, 2.100 billion instructions (+5.0% on abc, ticks were 7)', said)
        self.assertEqual(PAGE, self.page.read_text())

    def test_recorded_rows_come_back_and_the_rest_of_the_page_stays(self):
        self.run_with([(9, 50, 10**9), (None, 1000, 2 * 10**9)], '--record')
        self.run_with([(9, 60, 3 * 10**9)], '--record', '--anchors')
        page = self.page.read_text()
        self.assertEqual(PAGE.splitlines()[:4], page.splitlines()[:4])
        self.assertEqual(['| `a.json` | none | 9 | 50 | 1.000 | def |', '| `a.json` | its own | 9 | 60 | 3.000 | def |',
                          '| `b.json` | none | no route | 1,000 | 2.000 | def |', '', 'After it.'], page.splitlines()[4:])

    def test_only_cases_with_anchors_are_solved_with_them(self):
        measure, _ = self.run_with([(9, 60, 3 * 10**9)], '--anchors')
        self.assertEqual([('a.json', True)], [(call.args[0].name, call.args[1]) for call in measure.call_args_list])

    def test_a_solve_out_of_time_is_not_recorded(self):
        _, said = self.run_with([None], str(self.cases/'b.json'), '--record')
        self.assertIn('b.json: not finished', said)
        self.assertEqual(PAGE, self.page.read_text())


if __name__ == '__main__':
    unittest.main()
