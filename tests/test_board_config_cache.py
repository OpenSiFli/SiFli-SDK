# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools' / 'build'))
import board_config_cache
sys.path.pop(0)


class BoardConfigCacheTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.config = self.root / 'Kconfig'
        self.header = self.root / 'rtconfig.h'
        self.fragment = self.root / 'proj.conf'
        self.fragment.write_text('CONFIG_SAMPLE=y\n')
        self.config.write_text('config SAMPLE\n    bool "sample"\n'
                               'orsource "extra.conf"\norsource "part-*/Kconfig"\n')
        self.command = [sys.executable, str(ROOT / 'tools/kconfig/kconfig.py'),
                        '--handwritten-input-configs', str(self.config),
                        str(self.root / '.config'), str(self.header),
                        str(self.root / 'kconfiglist')]

    def resolve(self, hit=False):
        with patch.object(subprocess, 'call', wraps=subprocess.call) as call:
            self.assertEqual(board_config_cache.resolve(
                self.command, [str(self.fragment)], self.root), 0)
            self.assertEqual(call.call_count, 0 if hit else 1)
        return self.header.read_text()

    def test_content_and_outputs(self):
        original = self.resolve()
        self.assertEqual(self.resolve(hit=True), original)
        stamp = self.fragment.stat().st_mtime_ns
        self.fragment.write_text('CONFIG_SAMPLE=n\n')
        os.utime(self.fragment, ns=(stamp, stamp))
        changed = self.resolve()
        self.assertNotEqual(original, changed)
        self.header.write_text('broken')
        self.assertEqual(self.resolve(), changed)
        (self.root / '.kconfig-cache.json').write_text('{')
        self.assertEqual(self.resolve(), changed)
        with patch.dict(os.environ, {'KCONFIG_AUTOHEADER_HEADER': '/* changed */'}):
            self.assertIn('changed', self.resolve())

    def test_optional_and_glob(self):
        original = self.resolve()
        for path in (self.root / 'extra.conf', self.root / 'part-one/Kconfig'):
            path.parent.mkdir(exist_ok=True)
            path.write_text('config EXTRA\n    bool\n    default y\n')
            self.assertIn('EXTRA', self.resolve())
            self.assertIn('EXTRA', self.resolve(hit=True))
            path.unlink()
            self.assertEqual(self.resolve(), original)

    def test_environment_dependencies(self):
        with self.config.open('a') as stream:
            stream.write('config VERSION\n    string\n    default "$(SDK_TEST_VERSION)"\n'
                         'osource "$SDK_TEST_ROOT/optional"\n')
        with patch.dict(os.environ):
            os.environ.pop('SDK_TEST_VERSION', None)
            os.environ.pop('SDK_TEST_ROOT', None)
            self.resolve()
            os.environ['UNRELATED_SESSION_ID'] = 'different'
            self.resolve(hit=True)
            os.environ['SDK_TEST_VERSION'] = 'one'
            self.assertIn('one', self.resolve())
            (self.root / 'optional').write_text('config OTHER\n    bool\n    default y\n')
            os.environ['SDK_TEST_ROOT'] = str(self.root)
            self.assertIn('OTHER', self.resolve())

    def test_literal_percent_in_package_prompt(self):
        package = self.root / 'packages' / 'Kconfig'
        package.parent.mkdir()
        package.write_text('config VI_EXPAND\n'
                           r'    bool "Expand \"%\" and \"#\" in colon commands"' '\n')
        with self.config.open('a') as stream:
            stream.write('osource "$PKGS_ROOT/packages/Kconfig"\n')
        with patch.dict(os.environ, PKGS_ROOT=str(self.root)):
            original = self.resolve()
            self.assertEqual(self.resolve(hit=True), original)
            with package.open('a') as stream:
                stream.write('    default y\n')
            self.assertIn('VI_EXPAND', self.resolve())

    def test_dynamic_function_is_rechecked(self):
        with self.config.open('a') as stream:
            stream.write('$(info,Checking)\n')
        self.resolve()
        self.resolve()


if __name__ == '__main__':
    unittest.main()
