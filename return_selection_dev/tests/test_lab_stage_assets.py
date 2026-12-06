"""실제 등록자료를 쓰지 않는 얼굴 NPZ 형식 복원 검증. 모델 추론/DB 없음."""
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from lab_stage_assets import inspect_assets,prepare,FILES


class StageAssetsTests(unittest.TestCase):
    def fixture(self,folder):
        source=Path(folder)/'source';source.mkdir()
        arrays=(np.array(['synthetic-member']),np.array([[.1,.2,.3]],dtype=np.float32),np.array(['synthetic-source']))
        for name,array in zip(FILES,arrays):np.save(source/name,array,allow_pickle=False)
        return source,Path(folder)/'cache'

    def test_repackages_exact_bytes_without_changing_registered_values_or_source(self):
        with tempfile.TemporaryDirectory() as folder:
            source,cache=self.fixture(folder)
            original={name:(source/name).read_bytes() for name in FILES}
            self.assertEqual('recoverable',inspect_assets(source,cache)['state'])
            self.assertFalse(cache.exists())
            with patch('sqlite3.connect',side_effect=AssertionError('DB forbidden')):
                result=prepare(source,cache)
            self.assertEqual('verified_cache',result['state'])
            archive=cache/'face_db_insightface.npz'
            with zipfile.ZipFile(archive) as saved:
                self.assertEqual(set(FILES),set(saved.namelist()))
                for name in FILES:self.assertEqual(original[name],saved.read(name))
            with np.load(archive,allow_pickle=False) as saved:
                self.assertEqual((1,3),saved['embs'].shape)
            for name in FILES:self.assertEqual(original[name],(source/name).read_bytes())
            before={p.name:(p.stat().st_mtime_ns,hashlib.sha256(p.read_bytes()).hexdigest()) for p in (archive,cache/'manifest.json')}
            self.assertEqual('verified_cache',prepare(source,cache)['state'])
            after={p.name:(p.stat().st_mtime_ns,hashlib.sha256(p.read_bytes()).hexdigest()) for p in (archive,cache/'manifest.json')}
            self.assertEqual(before,after)

    def test_bad_source_is_rejected_before_cache_creation(self):
        for bad in (np.array([[float('nan')]],dtype=np.float32),np.array([[object()]],dtype=object),np.empty((0,3),dtype=np.float32)):
            with self.subTest(dtype=str(bad.dtype)),tempfile.TemporaryDirectory() as folder:
                source,cache=self.fixture(folder)
                np.save(source/'embs.npy',bad,allow_pickle=True)
                with self.assertRaises(ValueError):prepare(source,cache)
                self.assertFalse(cache.exists())

    def test_hash_mismatch_is_detected_and_explicit_prepare_atomically_repairs_cache(self):
        with tempfile.TemporaryDirectory() as folder:
            source,cache=self.fixture(folder);prepare(source,cache)
            archive=cache/'face_db_insightface.npz';archive.write_bytes(b'synthetic damaged cache')
            self.assertEqual('recoverable',inspect_assets(source,cache)['state'])
            prepare(source,cache)
            self.assertEqual('verified_cache',inspect_assets(source,cache)['state'])
            self.assertFalse(list(cache.glob('.face-*')))
            self.assertFalse(list(cache.glob('.manifest-*')))

    def test_existing_cache_models_user_directory_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            source,cache=self.fixture(folder);(cache/'models').mkdir(parents=True)
            with self.assertRaisesRegex(ValueError,'사용자 파일'):prepare(source,cache)
            self.assertTrue((cache/'models').is_dir())
            self.assertFalse((cache/'face_db_insightface.npz').exists())


if __name__=='__main__':unittest.main()
