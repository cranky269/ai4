"""Dated model must not replace the original model or rebuild dependencies."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('finetuned_download', ROOT / 'scripts/部署/M4-M5/download-finetuned.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


@unittest.skipUnless(sys.platform.startswith('linux'), 'Existing downloader uses Ubuntu fcntl')
class DatedModelTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.repo = Path(self.tmp.name)
        for relative in ['scripts/部署/M4-M5/resources', 'scripts/冲突库下载', 'lib/m4', 'lib/m4_onnx/model']:
            (self.repo / relative).mkdir(parents=True, exist_ok=True)
        for relative in ['scripts/部署/M4-M5/resources/finetuned-20261207.json', 'scripts/冲突库下载/install_m4_onnx_deps.sh']:
            (self.repo / relative).write_bytes((ROOT / relative).read_bytes())
        self.old = self.repo / 'lib/m4_onnx/model/yolo11s-drone.onnx'
        self.old.write_bytes(b'existing original model')
        self.marker = self.repo / 'lib/m4/existing-environment'
        self.marker.write_bytes(b'keep')

    def tearDown(self):
        self.assertEqual(self.old.read_bytes(), b'existing original model')
        self.assertEqual(self.marker.read_bytes(), b'keep')

    def test_missing_dependencies_are_not_created(self):
        other = self.repo / 'empty-repo'
        other.mkdir()
        relative = 'scripts/部署/M4-M5/resources/finetuned-20261207.json'
        (other / relative).parent.mkdir(parents=True)
        (other / relative).write_bytes((ROOT / relative).read_bytes())
        with self.assertRaises(ValueError):
            MODULE.download(other)
        self.assertFalse((other / 'lib').exists())

    def test_check_does_not_download_or_accept_original(self):
        with patch('urllib.request.OpenerDirector.open', side_effect=AssertionError('network forbidden')):
            with self.assertRaises(ValueError):
                MODULE.download(self.repo, check=True)

    def test_existing_wrong_dated_file_is_preserved(self):
        name = json.loads((ROOT / 'scripts/部署/M4-M5/resources/finetuned-20261207.json').read_text())['onnx']['name']
        dated = self.repo / 'lib/m4_onnx/model' / name
        dated.write_bytes(b'other work')
        with patch('urllib.request.OpenerDirector.open', side_effect=AssertionError('network forbidden')):
            with self.assertRaises(ValueError):
                MODULE.download(self.repo)
        self.assertEqual(dated.read_bytes(), b'other work')


if __name__ == '__main__':
    unittest.main()
