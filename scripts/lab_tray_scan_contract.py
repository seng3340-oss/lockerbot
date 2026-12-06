"""최신 기본 스캐너의 필터 계약과 호출별 관찰자. 원 함수·모델·전역 상태를 변경하지 않는다."""
import inspect
from types import FunctionType
import numpy as np


def scan_options(teaching, *, purpose="grasp", opening_mm=None, require_latest=True):
    from lab_entry_vision import LabVision
    import lab_entry as lab
    if purpose not in ("overview","grasp"):
        raise ValueError("관측 목적은 overview 또는 grasp입니다.")
    names=inspect.signature(LabVision.scan_items).parameters
    supported=all(name in names for name in ("finger_opening_mm","max_base_z_mm","require_axis"))
    if not supported:
        if require_latest:
            raise RuntimeError("최신 기본 스캔의 손가락/높이/관측 목적 API가 필요합니다. 기본 실행 경로를 병합하지 않고는 실물 연결하지 않습니다.")
        return {}
    width=lab.RG2_IDLE_OPENING/10. if opening_mm is None else float(opening_mm)
    if not np.isfinite(width) or not 0<=width<=lab.RG2_MAX_OPENING_MM:
        raise ValueError("관측 중 그리퍼 개방 폭이 유효하지 않습니다.")
    return dict(finger_opening_mm=width,max_base_z_mm=lab.tray_ceiling(teaching),require_axis=purpose=="grasp")


def observed_scan(capture, robot, calibration, *args, **kwargs):
    """기존 scan_items의 동일 code object를 사용한다. _predict만 호출별 namespace로 관찰한다.

    전역 monkeypatch/별도 카메라/추론 재실행 없음. 기존 잠금은 원 함수가 한 번 소유한다.
    """
    from lab_entry_vision import LabVision
    original=LabVision.scan_items
    predict=original.__globals__["_predict"]
    capture.scan_options=dict(kwargs)
    capture.scan_calibration=calibration
    def observe_predictions(*p,**k):
        found=tuple(predict(*p,**k))
        capture.raw_found=tuple({**d,"mask":d["mask"].copy()} for d in found)
        capture.decisions={}
        def items():
            for index,item in enumerate(found):
                capture.active_detection=index
                yield item
            capture.active_detection=None
        return items()
    namespace={**original.__globals__,"_predict":observe_predictions}
    function=FunctionType(original.__code__,namespace,original.__name__,original.__defaults__,original.__closure__)
    function.__kwdefaults__=original.__kwdefaults__
    result = function(capture,robot,calibration,*args,**kwargs)
    capture.bind_grasp_checks(result)
    return result
