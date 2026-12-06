"""원시각을 보존하는 관측 유효시간 판정. 계산/장비 대기 동작은 없다."""
import math


def observation_fresh(frames, now, max_age, *, reference="all_frames"):
    """native는 원본과 같은 배치 마지막 측정, 기존 엄격 모드는 개별 프레임 기준.

    모든 원프레임의 유한성/미래 시각은 기준과 무관하게 확인한다.
    최신 시각으로 덮어쓰거나 유효시간을 늘리지 않는다.
    """
    if reference not in ("all_frames", "batch"):
        raise ValueError("관측 시각 기준은 all_frames 또는 batch여야 합니다.")
    stamps = tuple(frame.captured_at for frame in frames)
    if (not stamps or not math.isfinite(now) or not math.isfinite(max_age) or max_age <= 0
            or any(not math.isfinite(stamp) or stamp > now for stamp in stamps)):
        return False
    return now - (max(stamps) if reference == "batch" else min(stamps)) <= max_age
