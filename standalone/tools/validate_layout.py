"""Verify that relocated evidence is present and byte-preserved."""
import hashlib
import json

from tools.paths import STANDALONE_ROOT


def verify():
    manifest=json.loads((STANDALONE_ROOT/'tools/layout-migration.json').read_text())
    preserved=0
    for row in manifest['files']:
        if row.get('retired'):
            assert not row['immutable'], row
            continue
        assert (STANDALONE_ROOT/row['new']).is_file(), row
        if row['immutable']:
            p=STANDALONE_ROOT/row['new']
            assert hashlib.sha256(p.read_bytes()).hexdigest()==row['originalSha256'],row
            preserved+=1
    return dict(relocatedFiles=len(manifest['files']),preservedEvidenceAndFixtures=preserved,passed=True)


def main():
    print(json.dumps(verify(),indent=2))


if __name__=='__main__':main()
