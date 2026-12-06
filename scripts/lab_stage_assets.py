"""기존 얼굴 등록 NPY의 형식만 읽기용 NPZ로 복원한다. 새 등록·모델 추론·DB 접속 없음."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import tempfile
import zipfile

import lab_entry as lab

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "training/face_recognition_test/face_db_insightface"
CACHE = ROOT / "runtime/stage-face"
FILES = ("names.npy", "embs.npy", "srcs.npy")


def inspect_assets(source=SOURCE, cache=CACHE):
    source, cache = Path(source), Path(cache)
    files = {name: source / name for name in FILES}
    if not all(path.is_file() for path in files.values()):
        return {"state": "missing", "source": str(source), "cache": str(cache), "identity_data_printed": False}
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in files.items()}
    packed, manifest = cache / "face_db_insightface.npz", cache / "manifest.json"
    valid = False
    if packed.is_file() and manifest.is_file():
        try:
            document = json.loads(manifest.read_text())
            with zipfile.ZipFile(packed) as archive:
                valid = (document.get("schema") == "lockerbot-face-repack-v1" and document.get("source_sha256") == hashes
                    and set(archive.namelist()) == set(FILES)
                    and all(hashlib.sha256(archive.read(name)).hexdigest() == hashes[name] for name in FILES)
                    and document.get("packed_sha256") == hashlib.sha256(packed.read_bytes()).hexdigest())
        except (OSError, ValueError, KeyError, zipfile.BadZipFile):
            pass
    models = cache / "models"
    correct_link = models.is_symlink() and models.resolve() == lab.FACE_MODELS.resolve()
    return {"state": "verified_cache" if valid and correct_link else "recoverable", "source": str(source),
            "cache": str(cache), "face_models": str(models), "source_sha256": hashes,
            "identity_data_printed": False, "format_only": True}


def prepare(source=SOURCE, cache=CACHE):
    source, cache = Path(source), Path(cache)
    status = inspect_assets(source, cache)
    if status["state"] == "verified_cache":
        return status
    if status["state"] == "missing":
        raise ValueError("기존 얼굴 등록 names/embs/srcs NPY 자료가 없습니다. 새 등록/Unknown 우회는 하지 않았습니다.")
    import numpy as np  # 명시 준비 단계에서만 배열의 형식/유한값을 검증한다.
    raw = {name: (source / name).read_bytes() for name in FILES}
    arrays = {name: np.load(io.BytesIO(data), allow_pickle=False) for name, data in raw.items()}
    names, embeddings, sources = (arrays[name] for name in FILES)
    if (names.ndim != 1 or sources.ndim != 1 or embeddings.ndim != 2 or len(names) == 0
            or len(names) != len(sources) or len(names) != len(embeddings) or embeddings.shape[1] == 0
            or names.dtype.kind not in "US" or sources.dtype.kind not in "US"
            or not np.issubdtype(embeddings.dtype, np.floating) or not np.isfinite(embeddings).all()):
        raise ValueError("기존 얼굴 등록 배열의 shape/type/유한값이 일관되지 않습니다. 원본은 변경하지 않았습니다.")
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in raw.items()}
    cache.mkdir(parents=True, exist_ok=True, mode=0o700)
    models = cache / "models"
    if models.exists() or models.is_symlink():
        if not models.is_symlink() or models.resolve() != lab.FACE_MODELS.resolve():
            raise ValueError("cache/models가 기존 모델 경로와 다릅니다. 사용자 파일을 교체하지 않았습니다.")
    else:
        models.symlink_to(lab.FACE_MODELS, target_is_directory=True)
    pending = []
    try:
        with tempfile.NamedTemporaryFile(dir=cache, prefix=".face-", suffix=".npz", delete=False) as temp:
            pending.append(Path(temp.name))
        with zipfile.ZipFile(pending[0], "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for name in FILES:
                archive.writestr(name, raw[name])  # ndarray 재저장/정규화 없이 원본 NPY 바이트 유지.
        if hashes != {name: hashlib.sha256((source / name).read_bytes()).hexdigest() for name in FILES}:
            raise ValueError("준비 중 원본 자료가 바뀌었습니다. 다시 확인하세요.")
        document = {"schema": "lockerbot-face-repack-v1", "source": str(source.resolve()),
                    "source_sha256": hashes, "packed_sha256": hashlib.sha256(pending[0].read_bytes()).hexdigest()}
        with tempfile.NamedTemporaryFile(dir=cache, prefix=".manifest-", suffix=".json", mode="w", delete=False) as temp:
            json.dump(document, temp, ensure_ascii=False, indent=2)
            temp.write("\n")
            pending.append(Path(temp.name))
        os.replace(pending[0], cache / "face_db_insightface.npz")
        os.replace(pending[1], cache / "manifest.json")
    finally:
        for path in pending:
            path.unlink(missing_ok=True)
    return inspect_assets(source, cache)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare", action="store_true", help="원본 등록 배열을 보존하며 읽기 캐시만 생성")
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--print-face-models", action="store_true", help="원본 DB 또는 검증된 읽기 캐시의 모델 인자만 출력")
    args = parser.parse_args(argv)
    # native의 실제 DB fallback 우선순위 유지. 이미 사용 가능한 원본 NPZ가 있으면 복원 불필요.
    from types import SimpleNamespace
    face = lab.face_settings(SimpleNamespace(face_models=lab.FACE_MODELS, test_unknown_face=False))
    if Path(face["db"]).is_file():
        status = {"state": "native_database_available", "face_models": str(lab.FACE_MODELS), "identity_data_printed": False}
    else:
        status = prepare() if args.prepare else inspect_assets()
    if args.print_face_models:
        if status["state"] not in ("native_database_available", "verified_cache"):
            parser.error("얼굴 등록 자료의 읽기 캐시 준비가 필요합니다. --prepare-assets를 사용하세요.")
        print(status["face_models"])
    elif args.json:
        # 개인정보/배열 내용은 보고하지 않는다. 원본 일치 해시는 내부 manifest에만 둔다.
        print(json.dumps({k:v for k,v in status.items() if k != "source_sha256"}, ensure_ascii=False, indent=2))
    else:
        print("얼굴 자료 형식 준비: " + status["state"])
    return 0 if status["state"] in ("native_database_available", "verified_cache") else 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError) as error:
        raise SystemExit(str(error))
