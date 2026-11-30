"""Load editable demo data. JSON never selects a database path or Python code."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .selection import Code
from .search_input import validate_search_views


class ConfigError(ValueError):
    """Configuration error with a readable field path."""


@dataclass(frozen=True)
class DemoConfig:
    path: Path
    users: tuple[dict, ...]
    items: tuple[dict, ...]
    scenarios: dict[str, dict]
    default_scenario: str

    def inventory(self, name):
        scenario = self.scenarios[name]
        selected = scenario.get("inventory_item_ids")
        items = self.items if selected is None else tuple(
            item for item in self.items if item["item_id"] in selected)
        return (*items, *scenario.get("additional_items", ()))


def _object(value, field, allowed, required=()):
    if not isinstance(value, dict):
        raise ConfigError(f"{field}: JSON 객체가 필요합니다.")
    unknown, missing = set(value) - set(allowed), set(required) - set(value)
    if unknown:
        raise ConfigError(f"{field}: 알 수 없는 항목 {', '.join(sorted(unknown))}")
    if missing:
        raise ConfigError(f"{field}: 필수 항목 누락 {', '.join(sorted(missing))}")


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f"{field}: 비어 있지 않은 문자열이 필요합니다.")


def _number(value, field, *, positive=False):
    try:
        valid = (not isinstance(value, bool) and isinstance(value, (int, float))
                 and math.isfinite(value) and (not positive or value > 0))
    except OverflowError:
        valid = False
    if not valid:
        raise ConfigError(f"{field}: {'양수인 ' if positive else ''}유한한 숫자가 필요합니다.")


def _boolean(value, field):
    if type(value) is not bool:
        raise ConfigError(f"{field}: true 또는 false가 필요합니다.")


def _ids(value, field):
    if not isinstance(value, list):
        raise ConfigError(f"{field}: 물품 ID 배열이 필요합니다.")
    for item_id in value:
        _text(item_id, field)
    if len(set(value)) != len(value):
        raise ConfigError(f"{field}: 중복 ID가 있습니다.")


def _item(value, field, user_ids):
    keys = ("item_id", "owner_id", "name", "kind", "status", "location")
    _object(value, field, keys, keys)
    for key in ("item_id", "owner_id", "name"):
        _text(value[key], f"{field}.{key}")
    if value["owner_id"] not in user_ids:
        raise ConfigError(f"{field}.owner_id: users에 등록되지 않은 사용자입니다.")
    if value["kind"] not in ("BELONGING", "ACCESS_CARD"):
        raise ConfigError(f"{field}.kind: BELONGING 또는 ACCESS_CARD가 필요합니다.")
    if value["status"] not in ("STORED", "WITH_USER", "ON_TRAY", "UNKNOWN"):
        raise ConfigError(f"{field}.status: 지원하지 않는 물품 상태입니다.")
    if value["status"] == "UNKNOWN":
        if value["location"] is not None:
            raise ConfigError(f"{field}.location: UNKNOWN은 null이어야 합니다.")
    else:
        _text(value["location"], f"{field}.location")


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ConfigError(f"JSON 키가 중복되었습니다: {key}")
        result[key] = value
    return result


def _invalid_number(value):
    raise ConfigError(f"JSON에 사용할 수 없는 숫자입니다: {value}")


def _execution_outcomes(outcomes, field, known_ids):
    if not isinstance(outcomes, dict):
        raise ConfigError(f"{field}: 물품 ID별 결과 객체가 필요합니다.")
    for item_id, result in outcomes.items():
        _text(item_id, f"{field} 물품 ID")
        result_field = f"{field}.{item_id}"
        if item_id not in known_ids:
            raise ConfigError(f"{result_field}: 등록할 물품 목록에 없는 ID입니다.")
        _object(result, result_field, ("outcome", "reason"), ("outcome",))
        if result["outcome"] not in ("SUCCESS", "FAILED_UNCHANGED", "UNKNOWN"):
            raise ConfigError(f"{result_field}.outcome: SUCCESS/FAILED_UNCHANGED/UNKNOWN이 필요합니다.")
        if not isinstance(result.get("reason", ""), str):
            raise ConfigError(f"{result_field}.reason: 문자열이 필요합니다.")
        if result["outcome"] != "SUCCESS":
            _text(result.get("reason"), f"{result_field}.reason")


def _retry_detection(mock, field):
    _object(mock, field, ("missing_item_ids", "failure_code"))
    _ids(mock.get("missing_item_ids", []), f"{field}.missing_item_ids")
    code = mock.get("failure_code")
    if code is not None:
        if (not isinstance(code, str) or code not in Code.__members__
                or Code[code] in (Code.OK, Code.PARTIAL_FAILURE, Code.NOT_FOUND)):
            raise ConfigError(f"{field}.failure_code: TIMEOUT 등 전체 실패 코드가 필요합니다.")
        if mock.get("missing_item_ids"):
            raise ConfigError(f"{field}: 전체 실패와 개별 누락을 동시에 지정할 수 없습니다.")


def load_config(path, *, allow_search=False):
    """Validate all scenarios up front; reject typos instead of ignoring them."""
    path = Path(path).expanduser().resolve()
    try:
        data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_unique_pairs,
                          parse_constant=_invalid_number)
    except (OSError, UnicodeError) as exc:
        raise ConfigError(f"설정 파일을 읽을 수 없습니다: {path}: {exc}") from exc
    except json.JSONDecodeError as exc:
        raise ConfigError(f"{path}:{exc.lineno}:{exc.colno}: JSON 문법 오류: {exc.msg}") from exc
    _object(data, "config", ("schema_version", "default_scenario", "users", "items", "scenarios"),
            ("schema_version", "users", "items", "scenarios"))
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ConfigError("schema_version: 지원하는 버전은 1입니다.")
    if not isinstance(data["users"], list) or not data["users"]:
        raise ConfigError("users: 한 명 이상의 사용자 배열이 필요합니다.")
    user_ids = set()
    for index, user in enumerate(data["users"]):
        field = f"users[{index}]"
        _object(user, field, ("user_id", "name"), ("user_id", "name"))
        _text(user["user_id"], f"{field}.user_id")
        _text(user["name"], f"{field}.name")
        if user["user_id"] in user_ids:
            raise ConfigError(f"{field}.user_id: 중복 사용자 ID입니다.")
        user_ids.add(user["user_id"])
    if not isinstance(data["items"], list):
        raise ConfigError("items: 물품 배열이 필요합니다. 물품이 없으면 []로 지정합니다.")
    item_ids = set()
    for index, item in enumerate(data["items"]):
        _item(item, f"items[{index}]", user_ids)
        if item["item_id"] in item_ids:
            raise ConfigError(f"items[{index}].item_id: 중복 물품 ID입니다.")
        item_ids.add(item["item_id"])
    scenarios = data["scenarios"]
    if not isinstance(scenarios, dict) or not scenarios:
        raise ConfigError("scenarios: 한 개 이상의 시나리오 객체가 필요합니다.")
    for name, scenario in scenarios.items():
        _text(name, "시나리오 이름")
        if name == "all":
            raise ConfigError("scenarios: all은 전체 실행용 예약 이름입니다.")
        field = f"scenarios.{name}"
        _object(scenario, field,
                ("description", "user_id", "task_type", "include_item_ids", "exclude_item_ids",
                 "return_access_card", "timeout_seconds", "session", "mock_detection",
                 "inventory_item_ids", "additional_items", "mock_execution") + (("search",) if allow_search else ()),
                ("user_id", "task_type"))
        _text(scenario["user_id"], f"{field}.user_id")
        if scenario["user_id"] not in user_ids:
            raise ConfigError(f"{field}.user_id: users에 등록되지 않은 사용자입니다.")
        if scenario["task_type"] not in ("GO_OUT", "CHECK_OUT"):
            raise ConfigError(f"{field}.task_type: GO_OUT 또는 CHECK_OUT이 필요합니다.")
        if "description" in scenario:
            _text(scenario["description"], f"{field}.description")
        for key in ("include_item_ids", "exclude_item_ids"):
            _ids(scenario.get(key, []), f"{field}.{key}")
        _boolean(scenario.get("return_access_card", False), f"{field}.return_access_card")
        _number(scenario.get("timeout_seconds", 30), f"{field}.timeout_seconds", positive=True)
        if "inventory_item_ids" in scenario:
            _ids(scenario["inventory_item_ids"], f"{field}.inventory_item_ids")
            if not set(scenario["inventory_item_ids"]) <= item_ids:
                raise ConfigError(f"{field}.inventory_item_ids: items에 없는 ID가 있습니다.")
        additional = scenario.get("additional_items", [])
        if not isinstance(additional, list):
            raise ConfigError(f"{field}.additional_items: 물품 배열이 필요합니다.")
        seen = set(item_ids)
        for index, item in enumerate(additional):
            _item(item, f"{field}.additional_items[{index}]", user_ids)
            if item["item_id"] in seen:
                raise ConfigError(f"{field}.additional_items[{index}]: 중복 물품 ID입니다.")
            seen.add(item["item_id"])
        session = scenario.get("session", {})
        _object(session, f"{field}.session", ("verified", "expires_in_seconds"))
        _boolean(session.get("verified", True), f"{field}.session.verified")
        _number(session.get("expires_in_seconds", 300), f"{field}.session.expires_in_seconds")
        mock = scenario.get("mock_detection", {})
        _object(mock, f"{field}.mock_detection", ("missing_item_ids", "failure_code"))
        _ids(mock.get("missing_item_ids", []), f"{field}.mock_detection.missing_item_ids")
        code = mock.get("failure_code")
        if code is not None:
            if (not isinstance(code, str) or code not in Code.__members__
                    or Code[code] in (Code.OK, Code.PARTIAL_FAILURE, Code.NOT_FOUND)):
                raise ConfigError(f"{field}.mock_detection.failure_code: TIMEOUT 등 전체 실패 코드가 필요합니다.")
            if mock.get("missing_item_ids"):
                raise ConfigError(f"{field}.mock_detection: 전체 실패와 개별 누락을 동시에 지정할 수 없습니다.")
        execution = scenario.get("mock_execution", {})
        execution_field = f"{field}.mock_execution"
        _object(execution, execution_field,
                ("enabled", "target_location", "outcomes", "retries", "record_failures", "record_retries"))
        _boolean(execution.get("enabled", False), f"{execution_field}.enabled")
        _text(execution.get("target_location", "tray:1"), f"{execution_field}.target_location")
        _execution_outcomes(execution.get("outcomes", {}), f"{execution_field}.outcomes", seen)
        failures = execution.get("record_failures", {})
        if not isinstance(failures, dict):
            raise ConfigError(f"{execution_field}.record_failures: 물품 ID별 저장 실패 설정이 필요합니다.")
        for item_id, failure in failures.items():
            failure_field = f"{execution_field}.record_failures.{item_id}"
            if item_id not in seen:
                raise ConfigError(f"{failure_field}: 등록할 물품 목록에 없는 ID입니다.")
            _object(failure, failure_field, ("before_save", "after_save"))
            for field_name in ("before_save", "after_save"):
                value = failure.get(field_name, 0)
                if type(value) is not int or value < 0:
                    raise ConfigError(f"{failure_field}.{field_name}: 0 이상의 정수가 필요합니다.")
        record_retries = execution.get("record_retries", [])
        if not isinstance(record_retries, list):
            raise ConfigError(f"{execution_field}.record_retries: 기록 재시도 배열이 필요합니다.")
        if (failures or record_retries) and not execution.get("enabled", False):
            raise ConfigError(f"{execution_field}: 저장 실패·기록 재시도 설정은 enabled=true가 필요합니다.")
        record_request_ids = set()
        for index, retry in enumerate(record_retries):
            record_field = f"{execution_field}.record_retries[{index}]"
            _object(retry, record_field, ("request_id",), ("request_id",))
            _text(retry["request_id"], f"{record_field}.request_id")
            if retry["request_id"] in record_request_ids:
                raise ConfigError(f"{record_field}.request_id: 기록 재시도 요청 ID가 중복되었습니다.")
            record_request_ids.add(retry["request_id"])
        retries = execution.get("retries", [])
        if not isinstance(retries, list):
            raise ConfigError(f"{execution_field}.retries: 순서대로 실행할 재시도 배열이 필요합니다.")
        if retries and not execution.get("enabled", False):
            raise ConfigError(f"{execution_field}: 재시도를 설정하려면 enabled=true여야 합니다.")
        retry_ids = set()
        for index, retry in enumerate(retries):
            retry_field = f"{execution_field}.retries[{index}]"
            _object(retry, retry_field, ("retry_id", "target_location", "outcomes", "mock_detection"), ("retry_id",))
            _text(retry["retry_id"], f"{retry_field}.retry_id")
            if retry["retry_id"] in retry_ids:
                raise ConfigError(f"{retry_field}.retry_id: 재시도 ID가 중복되었습니다.")
            retry_ids.add(retry["retry_id"])
            _text(retry.get("target_location", execution.get("target_location", "tray:1")),
                  f"{retry_field}.target_location")
            _execution_outcomes(retry.get("outcomes", {}), f"{retry_field}.outcomes", seen)
            _retry_detection(retry.get("mock_detection", {}), f"{retry_field}.mock_detection")
        if "search" in scenario:
            search = scenario["search"]
            search_field = f"{field}.search"
            _object(search, search_field, ("blockers", "temporary_location", "fail_temp_move_ids",
                                           "fail_restore_ids", "missing_after_clear", "view_angles_degrees",
                                           "fail_view_angles_degrees", "side_visible_at_degrees"))
            try:
                validate_search_views(search, seen)
            except ValueError as exc:
                raise ConfigError(f"{search_field}: {exc}") from exc
            _text(search.get("temporary_location", "buffer:1"), f"{search_field}.temporary_location")
            blockers = search.get("blockers", {})
            if not isinstance(blockers, dict):
                raise ConfigError(f"{search_field}.blockers: 대상 ID별 가리는 물품 목록이 필요합니다.")
            blocker_ids = set()
            for target_id, ids in blockers.items():
                if target_id not in seen:
                    raise ConfigError(f"{search_field}.blockers: 등록되지 않은 대상 ID입니다.")
                _ids(ids, f"{search_field}.blockers.{target_id}")
                if not set(ids) <= seen:
                    raise ConfigError(f"{search_field}.blockers.{target_id}: 등록되지 않은 물품입니다.")
                blocker_ids.update(ids)
            for key in ("fail_temp_move_ids", "fail_restore_ids", "missing_after_clear"):
                values = search.get(key, [])
                _ids(values, f"{search_field}.{key}")
                if not set(values) <= (seen if key == "missing_after_clear" else blocker_ids):
                    raise ConfigError(f"{search_field}.{key}: 해당 수색에 없는 물품 ID입니다.")
    default = data.get("default_scenario", next(iter(scenarios)))
    _text(default, "default_scenario")
    if default not in scenarios:
        raise ConfigError("default_scenario: scenarios에 없는 이름입니다.")
    return DemoConfig(path, tuple(data["users"]), tuple(data["items"]), scenarios, default)
