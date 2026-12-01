"""Explicit two-level drawer IDs; legacy drawer:2 is not assumed to mean level 2."""

import re


def is_card_holder(location):
    """An employee card slot on top of the locker, never a drawer level."""
    return isinstance(location, str) and re.fullmatch(r"badge-slot:[A-Za-z0-9_-]+", location) is not None


def drawer_location(drawer_id, level):
    if not isinstance(drawer_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", drawer_id):
        raise ValueError("서랍 ID는 영문·숫자·밑줄·하이픈으로 지정하세요.")
    if type(level) is not int or level not in (1, 2):
        raise ValueError("서랍 층은 1 또는 2여야 합니다.")
    return f"drawer:{drawer_id}:level:{level}"


def drawer_details(location):
    if not location:
        return {"drawer_id": None, "drawer_level": None}
    match = re.fullmatch(r"drawer:([A-Za-z0-9_-]+):level:([12])", location)
    if ":level:" in location and not match:
        raise ValueError("층을 포함한 서랍 위치는 drawer:<ID>:level:1 또는 :2여야 합니다.")
    return {"drawer_id": match.group(1) if match else None,
            "drawer_level": int(match.group(2)) if match else None}
