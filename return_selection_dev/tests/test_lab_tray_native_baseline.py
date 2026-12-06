"""원본 검사 자체가 변조·구버전 명세를 거부하며 Git 이력에 의존하지 않는지 확인한다."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from native_source_baseline import MANIFEST, SOURCE_PATHS, verify_native_sources

ROOT = Path(__file__).resolve().parents[2]


class NativeSourceBaselineTests(unittest.TestCase):
    def copy_sources(self, folder):
        root = Path(folder)
        for name in SOURCE_PATHS:
            target = root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        return root

    def test_exact_sources_pass_without_git_history_or_git_commands(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch('subprocess.run', side_effect=AssertionError('Git command forbidden')), \
                patch('subprocess.check_output', side_effect=AssertionError('Git command forbidden')):
            root = self.copy_sources(folder)
            self.assertFalse((root / '.git').exists())
            self.assertEqual(set(SOURCE_PATHS), set(verify_native_sources(root)))

    def test_changed_source_bytes_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = self.copy_sources(folder)
            source = root / SOURCE_PATHS[0]
            source.write_bytes(source.read_bytes() + b'\n# unexpected change\n')
            with self.assertRaisesRegex(AssertionError, '원본 불일치'):
                verify_native_sources(root)

    def test_old_commit_manifest_cannot_be_accepted(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'legacy.json'
            manifest = json.loads(MANIFEST.read_text(encoding='utf-8'))
            manifest['commit'] = 'd4dada51448a6eb66ed02a47b06348bfa8ac7873'
            path.write_text(json.dumps(manifest), encoding='utf-8')
            with self.assertRaisesRegex(AssertionError, '고정 최신 원본 명세'):
                verify_native_sources(ROOT, manifest_path=path)


if __name__ == '__main__':
    unittest.main()
