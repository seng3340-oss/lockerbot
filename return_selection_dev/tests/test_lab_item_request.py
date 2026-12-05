"""'립밤 줘'처럼 물품만 달라고 하면 외출인지 퇴근인지 되묻고, 그 반환 흐름으로 물품을 꺼내 준다."""

from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import lab_departure as dep  # noqa: E402
import lab_dialog  # noqa: E402
import lab_entry as lab  # noqa: E402

STORED = ["candy_can", "car_key", "ear_phone_case", "lip_balm"]


def dialog_with(heard, parsed):
    """heard: 들은 문장 차례, parsed: 그 문장마다의 GPT 해석(None = LLM 없음)."""
    heard, parsed = list(heard), list(parsed)
    dialog = lab_dialog.Dialog("x", speak=False, typed=True, input_fn=lambda prompt: heard.pop(0) if heard else "")
    dialog.understand = Mock(side_effect=lambda *a, **k: parsed.pop(0))
    dialog.spoken = []
    dialog.say = lambda text, **k: dialog.spoken.append(text)
    return dialog


class ItemRequestTests(unittest.TestCase):
    def test_item_requests_are_no_longer_unsupported(self):
        self.assertNotIn("RETURN", lab.UNSUPPORTED_TASK_TEXT)
        self.assertNotIn("NEED", lab.UNSUPPORTED_TASK_TEXT)
        self.assertEqual(("RETURN", "NEED"), lab.ITEM_REQUEST_INTENTS)

    def test_going_out_hands_out_the_item_named_first(self):
        dialog = dialog_with(["립밤 줘", "외출할게"],
                             [{"intent": "RETURN", "scope": "ONLY", "include": ["lip"], "exclude": []},
                              {"intent": "GO_OUT", "scope": "DEFAULT", "include": [], "exclude": []}])
        self.assertEqual("RETURN", dialog.ask_task("소은"))
        self.assertEqual("GO_OUT", dialog.ask_departure("소은"))
        self.assertIn("외출하시는 건가요, 퇴근하시는 건가요?", dialog.spoken[-1])
        self.assertEqual((["lip_balm"], []), dep.requested_items("GO_OUT", dialog.last_task, STORED))

    def test_items_named_in_the_answer_are_added(self):
        dialog = dialog_with(["립밤 줘", "외출할 건데 차키도 줘"],
                             [{"intent": "RETURN", "scope": "ONLY", "include": ["lip"], "exclude": []},
                              {"intent": "GO_OUT", "scope": "ONLY", "include": ["car_key"], "exclude": []}])
        dialog.ask_task("소은")
        self.assertEqual("GO_OUT", dialog.ask_departure("소은"))
        self.assertEqual((["car_key", "lip_balm"], []), dep.requested_items("GO_OUT", dialog.last_task, STORED))

    def test_leaving_follows_the_same_rule_as_one_sentence(self):
        for scope, expected in (("ONLY", ["lip_balm"]), ("DEFAULT", STORED)):  # '립밤만 줘' / '립밤 줘'(퇴근은 전부)
            dialog = dialog_with(["립밤 줘", "퇴근할게"],
                                 [{"intent": "RETURN", "scope": scope, "include": ["lip"], "exclude": []},
                                  {"intent": "CHECK_OUT", "scope": "DEFAULT", "include": [], "exclude": []}])
            dialog.ask_task("소은")
            self.assertEqual("CHECK_OUT", dialog.ask_departure("소은"))
            one_sentence = {"text": "", "parsed": {"scope": scope, "include": ["lip"], "exclude": []}}
            self.assertEqual(dep.requested_items("CHECK_OUT", one_sentence, STORED),
                             dep.requested_items("CHECK_OUT", dialog.last_task, STORED))
            self.assertEqual((expected, []), dep.requested_items("CHECK_OUT", dialog.last_task, STORED))

    def test_without_the_language_model_keywords_decide(self):
        dialog = dialog_with(["차키 줘", "외출할게"], [None, None])
        dialog.last_task = {"text": "차키 줘", "parsed": None}
        self.assertEqual("GO_OUT", dialog.ask_departure("소은"))
        self.assertEqual((["car_key"], []), dep.requested_items("GO_OUT", dialog.last_task, STORED))

    def test_an_unclear_answer_gives_up(self):
        dialog = dialog_with(["음", "글쎄"], [{"intent": "UNKNOWN"}, {"intent": "UNKNOWN"}])
        dialog.last_task = {"text": "립밤 줘", "parsed": None}
        self.assertIsNone(dialog.ask_departure("소은"))

    def test_resolve_item_request_returns_directly_without_asking_departure(self):
        storage = Mock()
        dialog = dialog_with(["립밤 줘"], [{"intent": "RETURN", "scope": "ONLY", "include": ["lip"], "exclude": []}])
        self.assertEqual("RETURN", dialog.ask_task("소은"))
        self.assertEqual("RETRIEVE_ITEMS", dep.resolve_item_request("RETURN", storage, "soeun", "소은", dialog))
        self.assertEqual([], dialog.spoken)
        self.assertEqual((["lip_balm"], []), dep.requested_items("RETRIEVE_ITEMS", dialog.last_task, STORED))

    def test_resolve_item_request_proposes_stored_item_for_need_and_confirms(self):
        storage = Mock()
        storage.list_items.return_value = [
            {"item_id": "lip_balm", "name": "lip_balm", "kind": "BELONGING", "status": "STORED"},
        ]
        dialog = dialog_with(
            ["입술이 건조해", "응 꺼내줘"],
            [
                {"intent": "NEED", "need": "lip_care", "scope": "DEFAULT", "include": [], "exclude": []},
                {"intent": "YES"},
            ],
        )
        self.assertEqual("NEED", dialog.ask_task("소은"))
        self.assertEqual("RETRIEVE_ITEMS", dep.resolve_item_request("NEED", storage, "soeun", "소은", dialog))
        self.assertIn("맡겨 두신 립밤, 꺼내 드릴까요?", dialog.spoken)
        self.assertEqual((["lip_balm"], []), dep.requested_items("RETRIEVE_ITEMS", dialog.last_task, STORED))

    def test_resolve_item_request_asks_which_item_when_vague(self):
        storage = Mock()
        dialog = dialog_with(
            ["물건 꺼내 줘", "차키 줘"],
            [
                {"intent": "RETURN", "scope": "DEFAULT", "include": [], "exclude": []},
                {"intent": "RETURN", "scope": "ONLY", "include": ["car_key"], "exclude": []},
            ],
        )
        self.assertEqual("RETURN", dialog.ask_task("소은"))
        self.assertEqual("RETRIEVE_ITEMS", dep.resolve_item_request("RETURN", storage, "soeun", "소은", dialog))
        self.assertIn("어떤 물품을 꺼내 드릴까요?", dialog.spoken)
        self.assertEqual((["car_key"], []), dep.requested_items("RETRIEVE_ITEMS", dialog.last_task, STORED))


if __name__ == "__main__":
    unittest.main()
