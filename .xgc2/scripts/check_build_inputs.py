#!/usr/bin/env python3
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[2]
lock = json.loads((root / '.xgc2/build-inputs/fs150.lock.json').read_text())
if not __debug__:
    raise SystemExit("Input verification requires assertions")
assert lock['schema'] == 'xsim.fs150-inputs.v1'
assert lock['input_digest'] == '225c36103ea0455368f13ba9399deff379088376ea02c276749e52b2e1fecba8'
digest = lock.pop('input_digest')
assert hashlib.sha256(json.dumps(lock, sort_keys=True, separators=(',', ':')).encode()).hexdigest() == digest
expected = {'scripts/generate_native_flight_model.py', 'models/fs150/iris.sdf', 'config/generated/fs150-sitl.params'}
assert set(lock['files']) == expected
for name, identity in lock['files'].items():
    data = (root / '.xgc2/build-inputs/fs150' / name).read_bytes()
    assert hashlib.sha256(data).hexdigest() == identity['sha256'], name
    assert len(data) == identity['size'], name
    blob = hashlib.sha1(('blob ' + str(len(data)) + '\0').encode() + data).hexdigest()
    assert blob == identity['git_blob'], name
print('PASS: exact owner FS150 source/blobs/SHA256 build inputs ' + digest)
