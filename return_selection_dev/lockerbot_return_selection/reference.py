"""Resolve the reference repository from code location, never the shell CWD."""

from pathlib import Path


def reference_root(dev_root=None):
    dev_root = Path(dev_root).resolve() if dev_root is not None else Path(__file__).resolve().parents[1]
    markers = ("ws_cobot2/src/lockerbot_storage/lockerbot_storage/__init__.py",
               "ws_cobot2/src/lockerbot_interfaces/action/ExecuteRobotStep.action")
    candidates = (dev_root.parent, dev_root.parent / "lockerbot")
    found = tuple(dict.fromkeys(candidate.resolve() for candidate in candidates
                                if all((candidate / marker).is_file() for marker in markers)))
    if len(found) != 1:
        raise ValueError("기준 저장소 경로를 하나로 확인할 수 없습니다. return_selection_dev는 "
                         "lockerbot 저장소 안 또는 lockerbot과 같은 상위 폴더에 두세요.")
    return found[0]


if __name__ == "__main__":
    print(reference_root())
