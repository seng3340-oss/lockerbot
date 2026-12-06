"""가벼운 Session 이벤트 저장. RGB-D/점군 저장·압축·장비 접근은 하지 않는다.

설정 검증과 writer 생성에서는 파일을 만들지 않는다. 첫 event에서만 고유 폴더를 만들고,
실패한 sink는 비활성화한다. OSError는 Session.event의 부가진단 보호 경계로 전달한다.
"""
import json
from pathlib import Path
import tempfile


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DIRECTORY = "runtime/stage-observation-events"


def _scalar(value):
    # 이벤트의 작은 NumPy 스칼라만 지원한다. 영상/점군 배열을 JSON으로 확장하지 않는다.
    if type(value).__module__.split(".")[0] == "numpy" and getattr(value, "ndim", None) == 0:
        return value.item()
    raise TypeError(f"이벤트 값은 JSON 통계여야 합니다: {type(value).__name__}")


class EventWriter:
    """한 Session의 통계 전용 sink. 수명 관리나 close가 필요한 외부 자원을 소유하지 않는다."""
    def __init__(self, directory):
        self.directory = Path(directory)
        self.session_directory = None
        self.disabled = False

    def event(self, event):
        if self.disabled:
            return
        try:
            try:
                line = json.dumps(event, ensure_ascii=False, allow_nan=False, default=_scalar) + "\n"
            except (TypeError, ValueError) as error:
                raise OSError(f"관측 부가 이벤트 직렬화 실패: {error}") from error
            if self.session_directory is None:
                self.directory.mkdir(parents=True, exist_ok=True)
                self.session_directory = Path(tempfile.mkdtemp(prefix="session-", dir=self.directory))
            with (self.session_directory / "events.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(line)
        except OSError:
            self.disabled = True
            raise

    def view(self, view):
        """원자료 보관은 별도 명시 경로의 책임이다. 여기서는 입력을 조회하지도 않는다."""


def build_event_writer_factory(config):
    """없거나 비활성인 설정은 None, 활성 설정은 context→새 writer factory를 반환한다.

    상대 경로는 실행 cwd와 무관하게 프로젝트 루트를 기준으로 한다. 이 함수와 반환한
    factory 호출은 파일 생성/쓰기와 무관하며 기존 카메라/로봇 context를 읽지 않는다.
    """
    if not isinstance(config, dict):
        raise ValueError("관측 설정은 object여야 합니다.")
    if "observation_logging" not in config:
        return None  # 기존 프로그램 주입 경로는 명시 선택 전까지 보존한다.
    settings = config["observation_logging"]
    if not isinstance(settings, dict) or set(settings) - {"enabled", "directory"}:
        raise ValueError("observation_logging은 enabled/directory 설정 object여야 합니다.")
    enabled = settings.get("enabled", True)
    directory = settings.get("directory", DEFAULT_DIRECTORY)
    if type(enabled) is not bool:
        raise ValueError("observation_logging.enabled는 true/false여야 합니다.")
    if not isinstance(directory, str) or not directory.strip() or "\0" in directory:
        raise ValueError("observation_logging.directory는 비어 있지 않은 경로 문자열이어야 합니다.")
    if not enabled:
        return None
    path = Path(directory).expanduser()
    if not path.is_absolute():
        path = PROJECT_ROOT / path
    return lambda context: EventWriter(path)
