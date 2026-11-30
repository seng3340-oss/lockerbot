"""Combine selection and perception checks; this never confirms physical return."""

from dataclasses import dataclass

from .perception import detection_queries
from .selection import Code, Issue, OperationStatus, SelectionError


@dataclass(frozen=True)
class OverallAssessment:
    status: OperationStatus
    recognized_item_ids: tuple[str, ...]
    unresolved_item_ids: tuple[str, ...]
    issues: tuple[Issue, ...]


def combine_results(plan, detection_results):
    """Require every selection and observation check to pass for overall OK.

    detection_results contains (DetectionQuery, DetectionCheck) pairs. Missing
    location results are failures, even if every received result was OK. Known
    partial observations are retained for diagnostics, not counted as returns.
    """
    expected = {query.location_id: query for query in detection_queries(plan)}
    seen, recognized = set(), set()
    issues = list(plan.issues)
    fallback_codes = {}
    for query, check in detection_results:
        if expected.get(query.location_id) != query:
            raise SelectionError(Code.INVALID_REQUEST, "전체 판정에 다른 요청의 인식 결과가 포함되었습니다.")
        if query.location_id in seen:
            raise SelectionError(Code.INVALID_REQUEST, "동일 위치의 인식 결과를 중복 합산할 수 없습니다.")
        seen.add(query.location_id)
        usable_ids = [item.item_id for item in check.usable_observations]
        target_ids = set(query.target_item_ids)
        if (len(set(usable_ids)) != len(usable_ids) or not set(usable_ids) <= target_ids
                or not set(check.missing_item_ids) <= target_ids
                or any(issue.item_id and issue.item_id not in target_ids for issue in check.issues)):
            raise SelectionError(Code.INVALID_REQUEST, "인식 확인 결과의 물품 ID가 요청과 일치하지 않습니다.")
        if check.status.success and (check.issues or check.missing_item_ids
                                     or set(usable_ids) != target_ids):
            raise SelectionError(Code.INVALID_REQUEST, "성공 인식 결과에 미확인 물품이 있습니다.")
        if check.status.code in (Code.OK, Code.PARTIAL_FAILURE):
            recognized.update(usable_ids)
        issues.extend(check.issues)
        if not check.status.success and not check.issues:
            issues.append(Issue(check.status.code, check.status.message))
        for item_id in query.target_item_ids:
            fallback_codes[item_id] = check.status.code if not check.status.success else Code.STATE_UNKNOWN

    unresolved = tuple(dict.fromkeys(
        (*plan.blocked_item_ids, *(item.item_id for item in plan.targets if item.item_id not in recognized))
    ))
    for item_id in unresolved:
        if not any(issue.item_id == item_id for issue in issues):
            issues.append(Issue(fallback_codes.get(item_id, Code.STATE_UNKNOWN),
                                "대상 물품의 유효한 인식 결과를 확인하지 못했습니다.", item_id))
    recognized_ids = tuple(item.item_id for item in plan.targets if item.item_id in recognized)
    if any(issue.code == Code.OK for issue in issues):
        raise SelectionError(Code.INVALID_REQUEST, "확인 필요 항목에 성공 코드가 포함되어 있습니다.")
    if not issues:
        status = OperationStatus(Code.OK, "반환 대상 선정·인식 확인 통과. 실제 반환은 수행하지 않았습니다.")
    else:
        codes = {issue.code for issue in issues}
        code = next(iter(codes)) if len(codes) == 1 and not recognized_ids else Code.PARTIAL_FAILURE
        required_card_missing = (plan.request.task_type == "CHECK_OUT" and any(
            item.kind == "ACCESS_CARD" and item.item_id in unresolved for item in plan.targets))
        message = ("필수 출입증을 확인하지 못해 퇴근 반환 준비 확인에 실패했습니다."
                   if required_card_missing else "반환 대상 선정·인식 확인을 모두 통과하지 못했습니다.")
        status = OperationStatus(code, message + " 실제 반환은 수행하지 않았습니다.")
    return OverallAssessment(status, recognized_ids, unresolved, tuple(issues))
