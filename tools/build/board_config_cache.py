# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: GPL-2.0-or-later

"""Reuse complete Kconfig outputs only while all inputs still match."""
import glob
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time


def _digest(command, files, manifest):
    # Include unset variables too. Do not persist environment values.
    names = set(manifest['env_names']) | {'srctree', 'CONFIG_', 'EDT_PICKLE'}
    names.update(k for k in os.environ if k.startswith(('KCONFIG_', 'PYTHON')))
    # SDK activation adds temporary directories to PATH on each invocation.
    state = [command, os.getcwd(), shutil.which(command[0]), sys.executable, sys.version,
             sorted((name, os.getenv(name)) for name in names)]
    for pattern, matches in manifest['patterns'].items():
        if sorted(glob.glob(pattern)) != matches:
            return None
    digest = hashlib.sha256(json.dumps(state).encode())
    for name in sorted(set(files)):
        path = Path(name)
        digest.update(os.fsencode(name))
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def resolve(command, fragments, build_dir):
    cache = Path(build_dir) / '.kconfig-cache.json'
    script = Path(command[1])
    inputs = [__file__, str(script), str(script.with_name('kconfiglib.py')),
              str(script.with_name('kconfigfunctions.py')), *fragments]
    outputs = command[-3:]
    args = command + fragments
    try:
        saved = json.loads(cache.read_text(encoding='utf-8'))
        files = inputs + saved['files'] + outputs
        if saved['digest'] and saved['digest'] == _digest(args, files, saved):
            return 0
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        pass

    with tempfile.TemporaryDirectory(dir=build_dir) as temp:
        manifest = Path(temp) / 'inputs.json'
        started = time.time_ns()
        result = subprocess.call(command[:2] + ['--dependency-manifest', str(manifest)]
                                 + command[2:] + fragments)
        if result:
            return result
        try:
            if not manifest.is_file():
                cache.unlink(missing_ok=True)
                return 0
            data = json.loads(manifest.read_text(encoding='utf-8'))
            files = inputs + data['files']
            data['digest'] = _digest(args, files + outputs, data)
            if data['digest'] and all(os.stat(f).st_mtime_ns < started for f in files):
                manifest.write_text(json.dumps(data), encoding='utf-8')
                os.replace(manifest, cache)
        except OSError:
            # A missing input or a locked cache should only cost a cache miss.
            pass
    return 0
