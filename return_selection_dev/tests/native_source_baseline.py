"""최신 완성본의 고정 원본 검사. Git 이력·장비·DB 접근 없이 바이트를 검증한다."""
import hashlib
import json
from pathlib import Path


PINNED_COMMIT = '166c26b6313c958541a0696f897e37aecd90a8d7'
PINNED_TREE = '89fdc83cf64823197b5dcc8cb6a6b04ffadc4884'
SOURCE_PATHS = ('scripts/lab_entry_vision.py', 'scripts/lab_card_geometry.py')
MANIFEST = Path(__file__).with_name('fixtures') / 'native-source-166c26b.json'


def content_identity(content):
    """Git blob 식별자에는 파일 길이와 blob 헤더를 포함한다."""
    return {
        'git_blob': hashlib.sha1(b'blob ' + str(len(content)).encode('ascii') + b'\0' + content).hexdigest(),
        'sha256': hashlib.sha256(content).hexdigest(),
        'size_bytes': len(content),
    }


def verify_native_sources(root, *, manifest_path=MANIFEST):
    """명시적으로 승격한 고정 명세와 일치해야 한다. 누락·변조는 skip 없이 실패한다.

    manifest_path는 명세 거부 시험을 위한 명시적 입력이며 환경변수나 Git ref로
    자동 선택하지 않는다. 기대 해시는 작업 트리에서 생성하지 않는다.
    """
    manifest = json.loads(Path(manifest_path).read_text(encoding='utf-8'))
    if (manifest.get('schema') != 1 or manifest.get('commit') != PINNED_COMMIT
            or manifest.get('tree') != PINNED_TREE
            or set(manifest.get('files', {})) != set(SOURCE_PATHS)):
        raise AssertionError('고정 최신 원본 명세의 버전·커밋·트리·경로가 일치하지 않습니다')
    verified = {}
    for path in SOURCE_PATHS:
        expected = manifest['files'][path]
        actual = content_identity((Path(root) / path).read_bytes())
        if actual != expected:
            raise AssertionError(f'{path}: 고정 Git {PINNED_COMMIT} 원본 불일치; expected={expected}, actual={actual}')
        verified[path] = actual
    return verified
