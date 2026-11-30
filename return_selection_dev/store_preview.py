"""JSON storage preparation preview; no model, motion or STORE event is used."""

import argparse
from dataclasses import asdict, is_dataclass
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from demo import _storage_class, resolve_config_path
from lockerbot_return_selection import AuthenticatedSession, DetectionQuery, Pose, SimulatedReturnExecutor, mock_detection
from lockerbot_return_selection.demo_config import (
    ConfigError, _boolean, _ids, _invalid_number, _item, _number, _object, _text, _unique_pairs,
)
from lockerbot_return_selection.store_planning import PlacementSlot, StoreRequest, plan_storage


def load_preview_config(path):
    data=json.loads(Path(path).read_text(),object_pairs_hook=_unique_pairs,parse_constant=_invalid_number)
    _object(data,"config",("schema_version","users","items","slots","scenarios"),
            ("schema_version","users","items","slots","scenarios"))
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ConfigError("schema_version: 1이 필요합니다.")
    for key in ("users","items","slots"):
        if not isinstance(data[key],list) or not data[key]:raise ConfigError(f"{key}: 비어 있지 않은 배열이 필요합니다.")
    users=set()
    for user in data["users"]:
        _object(user,"user",("user_id","name"),("user_id","name"))
        _text(user["user_id"],"user_id");_text(user["name"],"name")
        if user["user_id"] in users:raise ConfigError("user_id가 중복되었습니다.")
        users.add(user["user_id"])
    ids=set()
    for item in data["items"]:
        _item(item,"item",users)
        if item["item_id"] in ids:raise ConfigError("item_id가 중복되었습니다.")
        ids.add(item["item_id"])
    slot_ids=set()
    for slot in data["slots"]:
        required=("slot_id","location_id","frame_id","position","orientation","verified_empty")
        _object(slot,"slot",(*required,"valid_for_seconds"),required)
        for field in ("slot_id","location_id","frame_id"):_text(slot[field],field)
        if slot["slot_id"] in slot_ids:raise ConfigError("slot_id가 중복되었습니다.")
        slot_ids.add(slot["slot_id"])
        _boolean(slot["verified_empty"],"verified_empty")
        _number(slot.get("valid_for_seconds",5),"valid_for_seconds")
        for field,size in (("position",3),("orientation",4)):
            if not isinstance(slot[field],list) or len(slot[field]) != size:raise ConfigError(f"{field}: 길이 {size} 배열이 필요합니다.")
            for number in slot[field]:_number(number,field)
    if not isinstance(data["scenarios"],dict) or not data["scenarios"]:raise ConfigError("scenarios 객체가 필요합니다.")
    for name,scene in data["scenarios"].items():
        _text(name,"scenario name")
        _object(scene,name,("user_id","item_ids","source_location","preferred_levels","mock_detection",
                            "unavailable_slot_ids","item_overrides"),("user_id","item_ids"))
        if scene["user_id"] not in users:raise ConfigError(f"{name}: 등록되지 않은 사용자입니다.")
        _ids(scene["item_ids"],"item_ids")
        _text(scene.get("source_location","tray:1"),"source_location")
        if not isinstance(scene.get("preferred_levels",{}),dict):raise ConfigError("preferred_levels는 물품별 층 객체여야 합니다.")
        mock=scene.get("mock_detection",{})
        _object(mock,"mock_detection",("missing_item_ids",))
        _ids(mock.get("missing_item_ids",[]),"missing_item_ids")
        if not set(mock.get("missing_item_ids",[])) <= set(scene["item_ids"]):raise ConfigError("누락 ID는 요청 대상이어야 합니다.")
        _ids(scene.get("unavailable_slot_ids",[]),"unavailable_slot_ids")
        if not set(scene.get("unavailable_slot_ids",[])) <= slot_ids:raise ConfigError("알 수 없는 수납 위치입니다.")
        overrides=scene.get("item_overrides",{})
        if not isinstance(overrides,dict) or not set(overrides) <= ids:raise ConfigError("item_overrides에는 등록된 물품 ID가 필요합니다.")
        for item_id,changes in overrides.items():
            _object(changes,"item_overrides",("status","location"))
            original=next(i for i in data["items"] if i["item_id"] == item_id)
            _item({**original,**changes},"item_overrides",users)
    return data


def run(name,config,*,config_path):
    _storage_class()
    now=datetime.now(timezone.utc)
    scene=config["scenarios"][name]
    with SimulatedReturnExecutor() as owner:
        db=owner.storage
        for user in config["users"]:db.register_user(user["user_id"],user["name"])
        for original in config["items"]:
            item={**original,**scene.get("item_overrides",{}).get(original["item_id"],{})}
            db.register_item(**item,observed_at=now-timedelta(minutes=1))
        before=db.db_path.read_bytes()
        request=StoreRequest("store-preview",f"store-{name}",tuple(scene["item_ids"]),scene.get("source_location","tray:1"))
        session=AuthenticatedSession(request.session_id,scene["user_id"],now+timedelta(minutes=5),True)
        slots=tuple(PlacementSlot(s["slot_id"],s["location_id"],Pose(s["frame_id"],now,tuple(s["position"]),tuple(s["orientation"])),
                                  s["verified_empty"] and s["slot_id"] not in scene.get("unavailable_slot_ids",[]),
                                  now+timedelta(seconds=s.get("valid_for_seconds",5))) for s in config["slots"])
        query=DetectionQuery(request.session_id,request.task_id,request.source_location,request.item_ids,request.timeout_seconds)
        batch=mock_detection(query,now=now,missing_item_ids=tuple(scene.get("mock_detection",{}).get("missing_item_ids",[])))
        plan=plan_storage(db,request,session,batch,slots,now=now,preferred_levels=scene.get("preferred_levels",{}))
        assert db.db_path.read_bytes()==before
        assert all(not db.item_history(item["item_id"]) for item in config["items"])
        return {"scenario":name,"config_path":str(config_path),"simulated":True,"planning_status":plan.status.code.name,
                "ready_for_execution":plan.ready_for_execution,"message":plan.status.message,
                "targets":[{"item_id":t.item.item_id,"slot_id":t.slot.slot_id,"location":t.slot.location_id} for t in plan.targets],
                "issues":[asdict(i) for i in plan.issues],"planned_steps":plan.planned_steps(),
                "physical_store_executed":False,"db_changed":False}


def _json(value):
    if is_dataclass(value):return asdict(value)
    if isinstance(value,datetime):return value.isoformat()
    raise TypeError(type(value).__name__)


def main():
    parser=argparse.ArgumentParser(description="수납 대상·층·빈 위치·관측을 확인하는 읽기 전용 준비 판정")
    parser.add_argument("--config",default="store_preview_config.json")
    parser.add_argument("--scenario",default="store_two_levels")
    args=parser.parse_args()
    try:
        path=resolve_config_path(args.config)
        config=load_preview_config(path)
        names=tuple(config["scenarios"]) if args.scenario=="all" else (args.scenario,)
        results=[run(name,config,config_path=path) for name in names]
        for result in results:print(json.dumps(result,ensure_ascii=False,indent=2,default=_json))
    except (OSError,ValueError,KeyError) as exc:
        parser.error(str(exc))


if __name__=="__main__":
    main()
