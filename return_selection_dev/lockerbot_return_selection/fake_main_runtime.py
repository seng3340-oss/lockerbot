"""메인 executor를 보여주는 가짜 환경. ROS/소켓/실물 드라이버 연결은 없다.

실측 설정은 읽어 구조만 재사용하고, 채운 가짜 설정·업무 DB·실행 기록은
이 클래스가 만든 /tmp 폴더에만 둔다. 운영 DB를 열거나 초기화하지 않는다.
"""

from copy import deepcopy
from dataclasses import replace
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from .doosan_driver import DoosanRG2Backend, GripperSample, load_driver_settings
from .item_transfer import ItemTransferExecutor, TransferPolicy, context_from_storage
from .main_executor import MainExecutor
from .perception import DetectionBatch, Observation, Pose
from .reference import reference_root
from .robot_connection import ConnectionPolicy, Workspace
from .search_input import SearchCandidate, SearchScan
from .selection import AuthenticatedSession, Code, OperationStatus, SelectionError
from .store_planning import PlacementSlot
from .teaching import load_teaching
from .transfer_journal import TransferJournal


DEV_ROOT = Path(__file__).resolve().parents[1]


class FakeClock:
    def __init__(self):
        self.value = 1.

    def __call__(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class MemoryRobotServices:
    """기존 두산/RG2 호출 양식에 메모리 값만 반환하는 가짜 실행부."""

    def __init__(self, settings, clock):
        self.settings, self.clock = settings, clock
        self.calls = []
        self.actual = [0.] * 6
        self.grip = False
        self.fail_grip = False
        self.fail_move = False
        self.joint = settings.open_joint_rad

    def call(self, key, fields, timeout):
        self.calls.append((key, deepcopy(fields)))
        self.clock.sleep(.001)
        if key == "move_line" and self.fail_move:
            raise TimeoutError("가짜 이동 응답 유실")
        value = {"success": True}
        if key == "get_current_tcp":
            value["info"] = self.settings.tcp_name
        elif key == "get_robot_state":
            value["robot_state"] = 1
        elif key == "check_motion":
            value["status"] = 0
        elif key == "get_current_pose":
            value["pos"] = self.actual
        elif key == "move_line":
            self.actual = list(fields["pos"])
        elif key == "gripper_command":
            self.grip = fields["command"] != "o" and not self.fail_grip
            self.joint = .2 if self.grip else self.settings.open_joint_rad
        elif key in ("get_tool_digital_input", "get_ctrl_box_digital_input"):
            value["value"] = int(self.grip) if fields["index"] == self.settings.grip_index else 0
        elif key != "move_stop":
            raise ValueError(f"가짜 환경에서 지원하지 않는 서비스: {key}")
        return SimpleNamespace(**value)

    def gripper_sample(self, since, timeout):
        self.clock.sleep(.001)
        return GripperSample(self.joint, self.clock())

    def mutation_count(self):
        return sum(key in ("move_line", "gripper_command", "move_stop") for key, _ in self.calls)


class FakeMainRuntime:
    """사용자 제공 JSON 한 시나리오를 기존 실제 실행 로직까지 연결하는 가짜 환경."""

    def __init__(self, config):
        self.config = deepcopy(config)
        self.temporary = TemporaryDirectory(prefix="lockerbot-main-demo-")
        self.root = Path(self.temporary.name)
        self.clock = FakeClock()
        self.base_time = datetime(2026, 11, 30, 1, tzinfo=timezone.utc)
        self.poses = {}
        self.observations = {}
        self.slot_cache = {}
        self.record_attempts = {}
        self.scan_count = 0
        self.journal = None
        try:
            self._create_fixtures()
            self._create_storage()
            self.journal = TransferJournal(self.root / "journal", create=True)
            self.transport = MemoryRobotServices(self.settings, self.clock)
            self._wire_executor()
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        if self.journal is not None:
            self.journal.close()
        self.temporary.cleanup()

    def now(self):
        return self.base_time + timedelta(seconds=self.clock())

    def _create_fixtures(self):
        teaching = json.loads((DEV_ROOT / "robot_teaching.json").read_text())
        # Synthetic holder teaching exists only in this fake environment.
        for item in self.config['items']:
            if item['kind'] == 'ACCESS_CARD' and item['location'].startswith('badge-slot:'):
                teaching['stations'][item['location']] = dict.fromkeys(('approach', 'place', 'retreat'))
        teaching["base_frame"], teaching["tcp_frame"] = "fixture_base", "fixture_tcp"
        index = 0
        for drawer in teaching["drawers"].values():
            for group in (drawer["handle"], drawer["observation"]):
                for name in group:
                    group[name] = {"position": [.15 + .01 * index, .1, .5],
                                   "orientation": [0, 0, 0, 1], "taught": True}
                    index += 1
        for station in teaching["stations"].values():
            for name in station:
                station[name] = {"position": [.15 + .01 * index, .2, .5],
                                 "orientation": [0, 0, 0, 1], "taught": True}
                index += 1
        path = self.root / "teaching.json"
        path.write_text(json.dumps(teaching))
        self.teaching = load_teaching(path)
        self.connection_policy = ConnectionPolicy(True, Workspace("fixture_base", (0., 0., 0.), (1., 1., 1.), True))
        settings = json.loads((DEV_ROOT / "doosan_driver.json").read_text())
        settings["enabled"] = True
        settings["frames"] = dict(base_frame="fixture_base", tcp_frame="fixture_tcp",
                                  controller_tcp_name="fixture_tcp_preset", base_is_dr_base=True)
        settings["motion"].update(linear_speed_mm_s=10, angular_speed_deg_s=10,
            linear_acc_mm_s2=20, angular_acc_deg_s2=20, position_tolerance_m=.001, orientation_tolerance_deg=.5)
        settings["gripper"].update(enabled=True, joint_name="fixture_joint", open_joint_rad=-.5,
            joint_tolerance_rad=.01, close_command="300", force_limit_confirmed=True, busy_index=1, grip_index=2, feedback_source="tool", command_source="onrobot")
        path = self.root / "driver.json"
        path.write_text(json.dumps(settings))
        self.settings = load_driver_settings(path)

    def _create_storage(self):
        # 명시적인 프로젝트 경로로만 저장 패키지를 읽는다. 기본 운영 DB는 사용하지 않는다.
        import sys
        source = reference_root() / "ws_cobot2/src/lockerbot_storage"
        sys.path.insert(0, str(source))
        import lockerbot_storage
        if Path(lockerbot_storage.__file__).resolve() != (source / "lockerbot_storage/__init__.py").resolve():
            raise ValueError("다른 작업 디렉토리의 저장 모듈이 로드되었습니다.")
        self.storage = lockerbot_storage.Storage(self.root / "business.sqlite3")
        self.storage.initialize()
        user = self.config["user"]
        self.storage.register_user(user["id"], user["name"])
        self.session = AuthenticatedSession("fake-session", user["id"], self.now() + timedelta(minutes=10), True)
        for index, item in enumerate(self.config["items"]):
            self.storage.register_item(item["id"], user["id"], item["name"], item["kind"],
                status=item["status"], location=item["location"], observed_at=self.now() - timedelta(minutes=1))
            self.poses[item["id"]] = tuple(item["position"])

    def _wire_executor(self):
        self.driver = DoosanRG2Backend(self.teaching, self.connection_policy, self.settings,
            transport=self.transport, validate_path=self.validate_path, clock=self.clock, sleep=self.clock.sleep)
        self.item_executor = ItemTransferExecutor(self.driver, TransferPolicy(True, .05, 5., .01),
            journal=self.journal, resolve_context=self.resolve_context, transform_pose=self.transform_pose,
            validate_path=self.validate_path, verify_placement=self.verify_placement,
            record_result=self.record_result, wall_clock=self.now)
        self.main = MainExecutor(self.storage, self.item_executor, self,
            execution_enabled=True, wall_clock=self.now, monotonic=self.clock)

    def reopen(self):
        """같은 영속 기록으로 새 메인/물품 실행 객체를 만든다. 재동작은 하지 않는다."""
        self.journal.close()
        self.journal = TransferJournal(self.root / "journal")
        self._wire_executor()

    def physical_location(self, item_id):
        temporary = self.journal.temporary(item_id)
        if temporary is not None:
            return temporary["current_location"]
        return next(row["location"] for row in self.storage.list_items(self.session.user_id) if row["item_id"] == item_id)

    def observation(self, item_id):
        observation = Observation("fake-observation:" + item_id, item_id, "fake_item", .99,
            Pose("fixture_base", self.now(), self.poses[item_id], (1., 0., 0., 0.)), True,
            self.now() + timedelta(seconds=30))
        self.observations[item_id] = observation
        return observation

    def scan(self, query):
        self.scan_count += 1
        observations, missing, candidates = [], [], []
        faults = self.config.get("faults", {})
        angle = self.main._active.current_views.get(query.location_id, 0)
        blockers = self.config.get("blockers", {})
        for item_id in query.target_item_ids:
            remaining = [i for i in blockers.get(item_id, []) if self.physical_location(i) == query.location_id]
            visible_at = self.config.get("side_visible_at_degrees", {}).get(item_id)
            hidden = bool(remaining and (visible_at is None or angle < visible_at))
            if (item_id in faults.get("missing_item_ids", []) or hidden
                    or self.physical_location(item_id) != query.location_id):
                missing.append(item_id)
            else:
                observations.append(self.observation(item_id))
            if hidden:
                candidate_id = remaining[0]
                candidates.append(SearchCandidate(item_id, query.location_id, self.observation(candidate_id)))
        code = Code.OK if not missing else Code.PARTIAL_FAILURE if observations else Code.NOT_FOUND
        batch = DetectionBatch(OperationStatus(code, "가짜 위치별 인식"), tuple(observations), tuple(missing))
        return SearchScan(((query, batch),), tuple(candidates))

    def slots(self, locations, *, item_id="", preferred_pose=None):
        slots = []
        blocked = self.config.get("faults", {}).get("no_empty_locations", [])
        for location in locations:
            if location in blocked:
                continue
            for index in range(2):
                if preferred_pose is not None:
                    position = preferred_pose.position
                elif location.startswith("tray:"):
                    position = (.65 + index * .06, .55, .2)
                elif location.startswith("buffer:"):
                    position = (.4 + index * .06, .55, .2)
                else:
                    position = (.35 + index * .06, .1 if location.endswith(":1") else .35,
                                .2 if location.endswith(":1") else .4)
                occupied = any(self.physical_location(row["item_id"]) == location
                               and math.dist(position, self.poses[row["item_id"]]) < .02
                               for row in self.storage.list_items(self.session.user_id))
                if occupied:
                    continue
                pose = Pose("fixture_base", self.now(), tuple(position), (1., 0., 0., 0.))
                slot = PlacementSlot(f"fake-slot:{location}:{index}", location, pose, True,
                                     self.now() + timedelta(seconds=30))
                self.slot_cache[(location, pose.position)] = slot
                slots.append(slot)
                if preferred_pose is not None:
                    break
        return tuple(slots)

    def resolve_context(self, step):
        return context_from_storage(self.storage, self.session, step, self.observations[step.item_id],
            self.slot_cache[(step.target_location, step.place_pose.position)], journal=self.journal,
            open_drawer_locations=self.main.open_drawer_locations, close_command="200",
            grasp_profile_confirmed=True, now=self.now())

    def transform_pose(self, pose, base, tcp):
        if pose.frame_id != base:
            raise SelectionError(Code.POSE_INVALID, "가짜 환경의 기준 좌표계가 다릅니다.")
        return pose

    def validate_path(self, step, commands):
        """가짜 경로 검사. 실제 연결 함수로 재사용하면 안 된다."""
        faults = self.config.get("faults", {})
        item_id = getattr(step, "item_id", "")
        if (item_id in faults.get("reject_item_ids", [])
                or item_id in faults.get("reject_operations", {}).get(step.operation, [])):
            return OperationStatus(Code.EXECUTION_FAILED, "가짜 동작 전 거절: 물품 이동 없음")
        self.transport.fail_grip = item_id in faults.get("grip_failure_item_ids", [])
        self.transport.fail_move = item_id in faults.get("lost_move_item_ids", [])
        return OperationStatus(Code.OK, "가짜 경로 확인")

    def verify_placement(self, step, since, timeout):
        if step.item_id in self.config.get("faults", {}).get("placement_missing_item_ids", []):
            return None
        self.poses[step.item_id] = step.place_pose.position
        return self.observation(step.item_id)

    def record_result(self, **payload):
        item_id = payload["item_id"]
        self.record_attempts[item_id] = self.record_attempts.get(item_id, 0) + 1
        faults = self.config.get("faults", {})
        if item_id in faults.get("db_before_save_item_ids", []) and self.record_attempts[item_id] == 1:
            raise OSError("가짜 DB 저장 실패")
        event = self.storage.record_item_result(**payload)
        if item_id in faults.get("db_after_save_item_ids", []) and self.record_attempts[item_id] == 1:
            raise OSError("가짜 DB 저장 응답 유실")
        return event
