"""Locate lockerbot_voice config files and the (git-ignored) voice model folder."""
import os
from pathlib import Path

PACKAGE = "lockerbot_voice"
MODEL_SUBDIR = Path("models/voice")


def config_path(name):
    """config/<name> from the source tree (symlink install / tests) or the installed share folder."""
    local = Path(__file__).resolve().parents[1] / "config" / name
    if local.is_file():
        return local
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PACKAGE)) / "config" / name
    except (ImportError, LookupError):
        return local


def model_dir(override=""):
    """Voice model folder: explicit value > $LOCKERBOT_VOICE_MODELS > <lockerbot repo>/models/voice.

    The repo folder is found by walking up from this file (source tree or ws_cobot2/install) and the
    current directory, so it works for colcon builds inside the repo and in the web demo.
    """
    for value in (override, os.environ.get("LOCKERBOT_VOICE_MODELS", "")):
        if value:
            return Path(value).expanduser()
    for origin in (Path(__file__).resolve(), Path.cwd().resolve()):
        for parent in (origin, *origin.parents):
            candidate = parent / MODEL_SUBDIR
            if candidate.is_dir():
                return candidate
    return Path.home() / "lockerbot" / MODEL_SUBDIR
