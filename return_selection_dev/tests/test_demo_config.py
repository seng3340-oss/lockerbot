"""Exercise editable data independently of the user's demo_config.json edits."""

from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from _support import DEV_ROOT
from demo import _storage_class, resolve_config_path, run_scenario
from lockerbot_return_selection import Code, SelectionError
from lockerbot_return_selection.demo_config import ConfigError, load_config


class DemoConfigTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory(prefix="lockerbot-json-test-")
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.path = self.directory / "사용자 설정.json"
        self.data = {
            "schema_version": 1, "default_scenario": "my_out",
            "users": [{"user_id": "mine", "name": "직접 바꾼 이름"},
                      {"user_id": "other", "name": "다른 사용자"}],
            "items": [
                {"item_id": "my-card", "owner_id": "mine", "name": "내 카드",
                 "kind": "ACCESS_CARD", "status": "STORED", "location": "badge-slot:9"},
                {"item_id": "my-key", "owner_id": "mine", "name": "내 열쇠",
                 "kind": "BELONGING", "status": "STORED", "location": "drawer:9"},
                {"item_id": "my-wallet", "owner_id": "mine", "name": "내 지갑",
                 "kind": "BELONGING", "status": "STORED", "location": "drawer:10"},
                {"item_id": "other-key", "owner_id": "other", "name": "다른 열쇠",
                 "kind": "BELONGING", "status": "STORED", "location": "drawer:11"},
            ],
            "scenarios": {
                "my_out": {"user_id": "mine", "task_type": "GO_OUT"},
                "my_home": {"user_id": "mine", "task_type": "CHECK_OUT"},
            },
        }

    def config(self, data=None):
        self.path.write_text(json.dumps(self.data if data is None else data, ensure_ascii=False),
                             encoding="utf-8")
        return load_config(self.path)

    def cli(self, *args):
        return subprocess.run([sys.executable, str(DEV_ROOT / "demo.py"),
                               "--config", str(self.path), *args],
                              cwd=self.directory, capture_output=True, text=True)

    def test_custom_names_owners_and_locations_are_taken_from_json(self):
        result = run_scenario("my_out", config=self.config())
        self.assertEqual("mine", result["user_id"])
        self.assertEqual("직접 바꾼 이름", result["user_name"])
        self.assertEqual(["my-key", "my-wallet"], [i["item_id"] for i in result["return_targets"]])
        self.assertEqual(["내 열쇠", "내 지갑"], [i["name"] for i in result["return_targets"]])
        self.assertEqual(["drawer:9", "drawer:10"],
                         [i["source_location"] for i in result["return_targets"]])
        self.assertTrue(result["db_unchanged"])
        self.assertFalse(result["physical_return_executed"])

    def test_new_item_is_automatically_used_without_a_python_edit(self):
        self.data["items"].append({**self.data["items"][1], "item_id": "new-item", "name": "추가 물품"})
        result = run_scenario("my_out", config=self.config())
        self.assertIn("new-item", [i["item_id"] for i in result["return_targets"]])

    def test_checkout_always_adds_card_and_outing_can_opt_in(self):
        self.data["scenarios"]["my_out"]["return_access_card"] = True
        config = self.config()
        for name in ("my_out", "my_home"):
            with self.subTest(name=name):
                result = run_scenario(name, config=config)
                self.assertEqual("my-card", result["return_targets"][0]["item_id"])

    def test_include_and_exclude_can_be_changed_in_json(self):
        scenario = self.data["scenarios"]["my_out"]
        scenario["exclude_item_ids"] = []
        scenario["include_item_ids"] = ["my-key"]
        result = run_scenario("my_out", config=self.config())
        self.assertEqual(["my-key"], [i["item_id"] for i in result["return_targets"]])
        scenario["include_item_ids"] = []
        scenario["exclude_item_ids"] = ["my-key"]
        result = run_scenario("my_out", config=self.config())
        self.assertEqual(["my-wallet"], [i["item_id"] for i in result["return_targets"]])

    def test_inventory_subset_empty_and_card_only(self):
        scenario = self.data["scenarios"]["my_out"]
        scenario["inventory_item_ids"] = []
        result = run_scenario("my_out", config=self.config())
        self.assertEqual([], result["return_targets"])
        self.assertEqual([], result["mock_perception"])
        scenario = self.data["scenarios"]["my_home"]
        scenario["inventory_item_ids"] = ["my-card"]
        result = run_scenario("my_home", config=self.config())
        self.assertEqual(["my-card"], [i["item_id"] for i in result["return_targets"]])

    def test_additional_unknown_item_remains_a_blocker(self):
        self.data["scenarios"]["my_out"]["additional_items"] = [{
            "item_id": "lost", "owner_id": "mine", "name": "위치 불명",
            "kind": "BELONGING", "status": "UNKNOWN", "location": None,
        }]
        result = run_scenario("my_out", config=self.config())
        self.assertEqual("PARTIAL_FAILURE", result["selection_status"])
        self.assertEqual("lost", result["issues"][0]["item_id"])

    def test_missing_observation_is_applied_only_to_its_location(self):
        self.data["scenarios"]["my_home"]["mock_detection"] = {"missing_item_ids": ["my-key"]}
        result = run_scenario("my_home", config=self.config())
        checks = {i["location_id"]: i for i in result["mock_perception"]}
        self.assertEqual("OK", checks["badge-slot:9"]["recognition_status"])
        self.assertEqual("NOT_FOUND", checks["drawer:9"]["recognition_status"])
        self.assertEqual("OK", checks["drawer:10"]["recognition_status"])

    def test_configured_timeout_is_not_empty_inventory(self):
        self.data["scenarios"]["my_home"]["mock_detection"] = {"failure_code": "TIMEOUT"}
        result = run_scenario("my_home", config=self.config())
        self.assertEqual(3, len(result["return_targets"]))
        self.assertTrue(all(i["recognition_status"] == "TIMEOUT" for i in result["mock_perception"]))

    def test_unselected_mock_missing_id_is_a_configuration_error(self):
        self.data["scenarios"]["my_out"]["mock_detection"] = {"missing_item_ids": ["my-card"]}
        with self.assertRaisesRegex(ConfigError, "반환 대상으로 선정되지 않은"):
            run_scenario("my_out", config=self.config())

    def test_can_switch_user_without_leaking_other_inventory(self):
        self.data["scenarios"]["my_out"]["user_id"] = "other"
        result = run_scenario("my_out", config=self.config())
        self.assertEqual(["other-key"], [i["item_id"] for i in result["return_targets"]])

    def test_authentication_and_expiration_are_configurable(self):
        for settings, code in (({"verified": False}, Code.NOT_RECOGNIZED),
                               ({"expires_in_seconds": 0}, Code.SESSION_EXPIRED)):
            with self.subTest(settings=settings):
                self.data["scenarios"]["my_out"]["session"] = settings
                with self.assertRaises(SelectionError) as caught:
                    run_scenario("my_out", config=self.config())
                self.assertEqual(code, caught.exception.code)

    def test_invalid_schema_fields_and_references_are_rejected(self):
        invalid = []
        for key, value in (("schema_version", True), ("items", {}), ("users", []),
                           ("default_scenario", "missing"), ("scenarios", {})):
            data = deepcopy(self.data)
            data[key] = value
            invalid.append(data)
        for key, value in (("user_id", "missing"), ("task_type", "CHECK_IN"),
                           ("return_access_card", "false"), ("timeout_seconds", 0),
                           ("timeout_seconds", 10**1000),
                           ("inventory_item_ids", ["missing"]), ("include_item_ids", ["my-key", "my-key"]),
                           ("typo", True), ("mock_detection", {"failure_code": "OK"}),
                           ("mock_detection", {"failure_code": "TIMEOUT", "missing_item_ids": ["my-key"]})):
            data = deepcopy(self.data)
            data["scenarios"]["my_out"][key] = value
            invalid.append(data)
        for key, value in (("owner_id", "missing"), ("status", "BAD_STATE"),
                           ("status", "UNKNOWN"), ("location", None)):
            data = deepcopy(self.data)
            data["items"][0][key] = value
            invalid.append(data)
        data = deepcopy(self.data)
        data["items"].append(deepcopy(data["items"][0]))
        invalid.append(data)
        data = deepcopy(self.data)
        data["users"].append(deepcopy(data["users"][0]))
        invalid.append(data)
        for index, data in enumerate(invalid):
            with self.subTest(case=index), self.assertRaises(ConfigError):
                self.config(data)

    def test_json_syntax_duplicate_keys_and_nan_have_readable_errors(self):
        for text in ('{"schema_version":}', '{"users": [], "users": []}', '{"schema_version": NaN}'):
            self.path.write_text(text, encoding="utf-8")
            with self.subTest(text=text), self.assertRaises(ConfigError):
                load_config(self.path)
        with self.assertRaises(ConfigError):
            load_config(self.directory / "missing.json")

    def test_missing_scenario_and_different_project_module_are_rejected(self):
        with self.assertRaisesRegex(ConfigError, "설정에 없는 시나리오"):
            run_scenario("missing", config=self.config())
        import lockerbot_storage
        with patch.object(lockerbot_storage, "__file__", "/tmp/unrelated_project/__init__.py"):
            with self.assertRaisesRegex(ConfigError, "다른 작업 경로"):
                _storage_class()

    def test_cli_custom_config_and_default_scenario_work_from_another_directory(self):
        self.config()
        result = self.cli()
        self.assertEqual(0, result.returncode, result.stderr)
        output = json.loads(result.stdout)
        self.assertEqual(str(self.path), output["config_path"])
        self.assertEqual("my_out", output["scenario"])
        self.assertEqual("직접 바꾼 이름", output["user_name"])
        self.assertEqual(DEV_ROOT / "demo_config.json", resolve_config_path("demo_config.json"))
        # Relative --config is always anchored to demo.py, even under an unrelated CWD.
        listing = subprocess.run([sys.executable, str(DEV_ROOT / "demo.py"), "--list"],
                                 cwd=self.directory, capture_output=True, text=True)
        self.assertEqual(0, listing.returncode, listing.stderr)
        self.assertEqual(str(DEV_ROOT / "demo_config.json"), json.loads(listing.stdout)["config_path"])

    def test_cli_lists_configured_scenarios_and_unknown_names_fail_cleanly(self):
        self.config()
        listed = self.cli("--list")
        self.assertEqual(0, listed.returncode, listed.stderr)
        self.assertEqual(["my_out", "my_home"], list(json.loads(listed.stdout)["scenarios"]))
        invalid = self.cli("--scenario", "not-configured")
        self.assertEqual(2, invalid.returncode)
        self.assertIn("설정에 없는 시나리오", invalid.stderr)
        self.assertNotIn("Traceback", invalid.stderr)

    def test_cli_rejects_bad_json_without_a_python_traceback(self):
        self.path.write_text('{"users":', encoding="utf-8")
        result = self.cli()
        self.assertEqual(2, result.returncode)
        self.assertIn("JSON 문법 오류", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_cli_overall_verdict_for_normal_and_missing_key_outing(self):
        scenario = self.data["scenarios"]["my_out"]
        scenario["include_item_ids"] = ["my-key"]
        for missing, expected in (([], "OK"), (["my-key"], "NOT_FOUND")):
            with self.subTest(missing=missing):
                scenario["mock_detection"] = {"missing_item_ids": missing}
                self.config()
                completed = self.cli("--scenario", "my_out")
                self.assertEqual(0, completed.returncode, completed.stderr)
                result = json.loads(completed.stdout)
                self.assertEqual("OK", result["selection_status"])
                self.assertEqual(expected, result["overall_status"])
                self.assertEqual(not missing, result["overall_success"])
                self.assertEqual(missing, result["unresolved_item_ids"])
                self.assertEqual("SELECTION_AND_PERCEPTION", result["overall_scope"])
                self.assertTrue(result["db_unchanged"])
                self.assertFalse(result["physical_return_executed"])

    def test_cli_overall_verdict_for_normal_and_missing_card_checkout(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        for missing, expected in (([], "OK"), (["my-card"], "PARTIAL_FAILURE")):
            with self.subTest(missing=missing):
                scenario["mock_detection"] = {"missing_item_ids": missing}
                self.config()
                completed = self.cli("--scenario", "my_home")
                self.assertEqual(0, completed.returncode, completed.stderr)
                result = json.loads(completed.stdout)
                self.assertEqual("OK", result["selection_status"])
                self.assertEqual(expected, result["overall_status"])
                self.assertEqual(not missing, result["overall_success"])
                self.assertEqual(missing, result["unresolved_item_ids"])
                if missing:
                    self.assertIn("필수 출입증", result["overall_message"])
                    self.assertEqual(["my-key"], result["recognized_item_ids"])

    def test_cli_simulated_normal_and_partial_returns_are_recorded_per_item(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        for failed, expected in ((False, "OK"), (True, "PARTIAL_FAILURE")):
            with self.subTest(failed=failed):
                scenario["mock_execution"] = {
                    "enabled": True, "target_location": "tray:99",
                    "outcomes": {"my-card": {"outcome": "FAILED_UNCHANGED", "reason": "미이동 확인"}}
                    if failed else {},
                }
                self.config()
                completed = self.cli("--scenario", "my_home")
                self.assertEqual(0, completed.returncode, completed.stderr)
                result = json.loads(completed.stdout)
                self.assertTrue(result["pre_execution_success"])
                self.assertEqual(expected, result["overall_status"])
                self.assertEqual(not failed, result["overall_success"])
                self.assertTrue(result["simulated_return_executed"])
                self.assertFalse(result["physical_return_executed"])
                self.assertFalse(result["db_unchanged"])
                self.assertEqual("TEMPORARY_SIMULATION_ONLY", result["db_scope"])
                items = {i["item_id"]: i for i in result["db_after"]}
                self.assertEqual("ON_TRAY", items["my-key"]["status"])
                self.assertEqual("tray:99", items["my-key"]["location"])
                self.assertEqual("STORED" if failed else "ON_TRAY", items["my-card"]["status"])
                self.assertEqual("STORED", items["my-wallet"]["status"])
                self.assertEqual("FAILED_UNCHANGED" if failed else "SUCCESS",
                                 result["item_history"]["my-card"][0]["outcome"])
                self.assertEqual(1, len(result["item_history"]["my-key"]))
                self.assertEqual([], result["item_history"]["my-wallet"])

    def test_cli_recognition_failure_prevents_simulated_returns_and_history_writes(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        scenario["mock_detection"] = {"missing_item_ids": ["my-card"]}
        scenario["mock_execution"] = {"enabled": True}
        result = run_scenario("my_home", config=self.config())
        self.assertFalse(result["pre_execution_success"])
        self.assertFalse(result["overall_success"])
        self.assertTrue(result["simulation"]["blocked"])
        self.assertFalse(result["simulated_return_executed"])
        self.assertEqual([], result["simulation"]["item_results"])
        self.assertTrue(result["db_unchanged"])
        self.assertTrue(all(not events for events in result["item_history"].values()))

    def test_invalid_execution_json_settings_are_rejected(self):
        for execution in (
            {"enabled": "true"}, {"target_location": ""}, {"db_path": "/tmp/other.sqlite3"},
            {"outcomes": []}, {"outcomes": {"missing": {"outcome": "SUCCESS"}}},
            {"outcomes": {"my-card": {"outcome": "BAD"}}},
            {"outcomes": {"my-card": {"outcome": "FAILED_UNCHANGED"}}},
            {"outcomes": {"my-card": {"outcome": "UNKNOWN", "reason": 123}}},
        ):
            with self.subTest(execution=execution):
                data = deepcopy(self.data)
                data["scenarios"]["my_home"]["mock_execution"] = execution
                with self.assertRaises(ConfigError):
                    self.config(data)

    def test_cli_retry_only_failed_item_and_records_a_new_event(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        scenario["mock_execution"] = {
            "enabled": True,
            "outcomes": {"my-card": {"outcome": "FAILED_UNCHANGED", "reason": "최초 미이동 확인"}},
            "retries": [{"retry_id": "try-again", "outcomes": {}}],
        }
        self.config()
        completed = self.cli("--scenario", "my_home")
        self.assertEqual(0, completed.returncode, completed.stderr)
        value = json.loads(completed.stdout)
        self.assertEqual("PARTIAL_FAILURE", value["simulation"]["status"])
        self.assertEqual("OK", value["overall_status"])
        self.assertTrue(value["overall_success"])
        retry = value["retry_attempts"][0]
        self.assertEqual(["my-card"], retry["target_item_ids"])
        self.assertEqual(["my-key"], retry["skipped_completed_item_ids"])
        self.assertEqual(["FAILED_UNCHANGED", "SUCCESS"],
                         [e["outcome"] for e in value["item_history"]["my-card"]])
        self.assertEqual(1, len(value["item_history"]["my-key"]))
        self.assertEqual([], value["item_history"]["my-wallet"])
        first = value["item_history"]["my-card"][0]
        second = value["item_history"]["my-card"][1]
        self.assertNotEqual(first["event_id"], second["event_id"])
        self.assertLess(first["occurred_at"], second["occurred_at"])
        self.assertFalse(value["physical_return_executed"])

    def test_cli_repeated_retry_failure_preserves_partial_overall_status(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        failed = {"my-card": {"outcome": "FAILED_UNCHANGED", "reason": "미이동 확인"}}
        scenario["mock_execution"] = {"enabled": True, "outcomes": failed,
                                      "retries": [{"retry_id": "retry-1", "outcomes": failed}]}
        value = run_scenario("my_home", config=self.config())
        self.assertEqual("PARTIAL_FAILURE", value["overall_status"])
        self.assertFalse(value["overall_success"])
        self.assertEqual(["my-key"], list(value["completed_item_ids"]))
        self.assertEqual(["my-card"], list(value["unresolved_item_ids"]))
        self.assertEqual(2, len(value["item_history"]["my-card"]))
        self.assertEqual(1, len(value["item_history"]["my-key"]))

    def test_cli_does_not_retry_a_return_that_was_never_started(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["mock_detection"] = {"missing_item_ids": ["my-card"]}
        scenario["mock_execution"] = {"enabled": True, "retries": [{"retry_id": "retry-1"}]}
        value = run_scenario("my_home", config=self.config())
        self.assertFalse(value["overall_success"])
        self.assertEqual([], value["retry_attempts"])
        self.assertTrue(value["retry_skipped_reason"])
        self.assertTrue(value["db_unchanged"])

    def test_invalid_retry_json_is_rejected_before_execution(self):
        for execution in (
            {"enabled": False, "retries": [{"retry_id": "r1"}]},
            {"enabled": True, "retries": {}},
            {"enabled": True, "retries": [{}]},
            {"enabled": True, "retries": [{"retry_id": "r1"}, {"retry_id": "r1"}]},
            {"enabled": True, "retries": [{"retry_id": "r1", "db_path": "/tmp/other"}]},
            {"enabled": True, "retries": [{"retry_id": "r1", "mock_detection": {"failure_code": "OK"}}]},
            {"enabled": True, "retries": [{"retry_id": "r1", "outcomes": {"my-card": {"outcome": "UNKNOWN"}}}]},
        ):
            with self.subTest(execution=execution):
                data = deepcopy(self.data)
                data["scenarios"]["my_home"]["mock_execution"] = execution
                with self.assertRaises(ConfigError):
                    self.config(data)

    def test_cli_record_retry_reuses_payload_and_never_increases_return_counts(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["include_item_ids"] = ["my-key"]
        for fault, recovered in (({"before_save": 1}, True), ({"after_save": 1}, True),
                                  ({"before_save": 2}, False)):
            with self.subTest(fault=fault):
                scenario["mock_execution"] = {
                    "enabled": True, "record_failures": {"my-key": fault},
                    "record_retries": [{"request_id": "save-1"}],
                }
                self.config()
                completed = self.cli("--scenario", "my_home")
                self.assertEqual(0, completed.returncode, completed.stderr)
                value = json.loads(completed.stdout)
                self.assertEqual("STORAGE_ERROR", value["simulation"]["status"])
                self.assertEqual("OK" if recovered else "STORAGE_ERROR", value["overall_status"])
                self.assertEqual(recovered, value["overall_success"])
                self.assertEqual({"my-card": 1, "my-key": 1}, value["simulated_return_counts"])
                self.assertEqual(value["simulated_return_counts_after_initial_execution"], value["simulated_return_counts"])
                recorded = value["record_retry_attempts"][0]
                self.assertFalse(recorded["return_executed"])
                self.assertEqual(recorded["return_counts_before"], recorded["return_counts_after"])
                self.assertEqual(recovered, recorded["record_success"])
                original = next(i for i in value["simulation"]["item_results"] if i["item_id"] == "my-key")
                resent = recorded["item_results"][0]
                for field in ("event_id", "user_id", "item_id", "action", "outcome", "target_location",
                              "occurred_at", "expected_updated_at", "reason"):
                    self.assertEqual(original[field], resent[field], field)
                self.assertEqual(2, value["record_attempt_counts"][original["event_id"]])
                self.assertEqual(1, len(value["item_history"]["my-card"]))
                self.assertEqual(1 if recovered else 0, len(value["item_history"]["my-key"]))
                self.assertEqual([], value["retry_attempts"])
                self.assertFalse(value["physical_return_executed"])

    def test_cli_record_retry_is_skipped_when_no_return_was_attempted(self):
        scenario = self.data["scenarios"]["my_home"]
        scenario["mock_detection"] = {"missing_item_ids": ["my-card"]}
        scenario["mock_execution"] = {"enabled": True, "record_retries": [{"request_id": "save-1"}]}
        value = run_scenario("my_home", config=self.config())
        self.assertEqual([], value["record_retry_attempts"])
        self.assertTrue(value["record_retry_skipped_reason"])
        self.assertEqual({}, value["simulated_return_counts"])
        self.assertTrue(value["db_unchanged"])

    def test_invalid_record_retry_json_settings_are_rejected(self):
        for execution in (
            {"enabled": False, "record_retries": [{"request_id": "save-1"}]},
            {"enabled": True, "record_retries": {}},
            {"enabled": True, "record_retries": [{}]},
            {"enabled": True, "record_retries": [{"request_id": "s1"}, {"request_id": "s1"}]},
            {"enabled": True, "record_retries": [{"request_id": "s1", "outcome": "SUCCESS"}]},
            {"enabled": True, "record_failures": {"my-key": {"before_save": -1}}},
            {"enabled": True, "record_failures": {"my-key": {"before_save": True}}},
            {"enabled": True, "record_failures": {"missing": {"after_save": 1}}},
            {"enabled": True, "record_failures": {"my-key": {"db_path": "/tmp/other"}}},
        ):
            with self.subTest(execution=execution):
                data = deepcopy(self.data)
                data["scenarios"]["my_home"]["mock_execution"] = execution
                with self.assertRaises(ConfigError):
                    self.config(data)


if __name__ == "__main__":
    unittest.main()
