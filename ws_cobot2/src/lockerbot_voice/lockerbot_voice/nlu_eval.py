"""Score NLU pipelines on test/data/utterances.csv (accuracy, goal match, GPT tokens, time).

  ros2 run lockerbot_voice evaluate_nlu --pipelines rules+formalizer,rules+gpt,gpt-v1 [--env .env]
        [--plan] [--json out.json]

Intent accuracy: intent matches and every non-empty expected field (scope, include, exclude, need)
matches. Empty expected scope/need is not graded. include/exclude compare as sets.
Goal accuracy: the goal conditions (lockerbot_voice.goals) equal the `goal` column (route, macro,
at_end set, always set; ASK_USER/QUERY/CANCEL compare by route). keep_violations counts rows where an
item the user excluded would be handed back — the error that hurts a user most.
--plan: also compiles every TASK goal on a demo world (lockerbot_world, user soeun at work) and runs A*;
plan_success = share of those that produce a plan. A failed plan is sent back to the Formalizer once with
the diagnosis (Planning Manager) when the pipeline has one; repairs counts those retries.
"""
import argparse
import csv
import json
import os
from pathlib import Path

from . import goals as G

FIELDS = ("intent", "scope", "include", "exclude", "need")


def default_csv():
    local = Path(__file__).resolve().parents[1] / "test" / "data" / "utterances.csv"
    if local.is_file():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("lockerbot_voice")) / "test" / "data" / "utterances.csv"


def load_rows(path=None):
    with open(path or default_csv(), encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def split(value):
    return sorted(v for v in (value or "").split(";") if v)


def grade(row, parsed):
    """{field: True/False} for graded fields."""
    got = {"intent": parsed.get("intent"), "scope": parsed.get("scope") or "",
           "include": sorted(parsed.get("include") or []), "exclude": sorted(parsed.get("exclude") or []),
           "need": parsed.get("need") or ""}
    result = {"intent": got["intent"] == row["intent"]}
    if row["scope"]:
        result["scope"] = got["scope"] == row["scope"]
    result["include"] = got["include"] == split(row["include"])
    result["exclude"] = got["exclude"] == split(row["exclude"])
    if row["need"]:
        result["need"] = got["need"] == row["need"]
    return result


def grade_goal(row, goal):
    """(goal_correct or None when the row has no goal label, keep_violation)."""
    expected = G.parse(row.get("goal", ""))
    if expected is None:
        return None, False
    return G.key(goal) == G.key(expected), G.violates_keep(expected, goal)


class PlanCheck:
    """--plan: compile goals on a demo world and run A* (and the Formalizer repair once on failure)."""

    MACRO_OK = {None, "GO_OUT", "CHECK_OUT"}        # what the demo user (soeun, at work) can do

    def __init__(self, user="soeun"):
        import sys
        import tempfile
        src = Path(__file__).resolve().parents[2]
        for package in ("lockerbot_world", "lockerbot_storage"):
            if str(src / package) not in sys.path:
                sys.path.insert(0, str(src / package))
        from lockerbot_world.demo_db import seed
        from lockerbot_world.world import WorldModel
        self.user, self.world = user, WorldModel()
        self.world.load_storage(seed(Path(tempfile.mkdtemp()) / "eval.sqlite3"))

    def applies(self, row):
        expected = G.parse(row.get("goal", ""))
        return bool(expected) and expected["route"] == "TASK" and expected.get("macro") in self.MACRO_OK

    def explore(self, text):
        return self.world.ground(self.user, text)

    def __call__(self, goal):
        from lockerbot_world.planner import NoPlan, astar
        from lockerbot_world.tasks import TaskRejected, build_problem_from_goals
        if goal.get("route") != "TASK":
            return False, {"code": "NOT_A_TASK", "route": goal.get("route")}
        try:
            astar(build_problem_from_goals(self.world, self.user, goal)[0])
            return True, None
        except (TaskRejected, NoPlan) as error:
            return False, error.diagnosis


def evaluate(pipeline, rows, on_row=None, plan=None):
    results = []
    for index, row in enumerate(rows):
        trace = pipeline(row["text"], row["pending"] or None)
        marks = grade(row, trace.parsed)
        goal_ok, violation = grade_goal(row, trace.goal)
        item = {"index": index, "text": row["text"], "pending": row["pending"], "risk": row["risk"] == "1",
                "expected": {k: row[k] for k in FIELDS}, "expected_goal": row.get("goal", ""),
                "correct": all(marks.values()), "marks": marks, "goal_correct": goal_ok,
                "keep_violation": violation, "tokens_by_stage": trace.tokens_by_stage, **trace.as_dict()}
        if plan is not None and plan.applies(row):
            ok, diagnosis = plan(trace.goal)
            item["plan"] = {"ok": ok, "diagnosis": diagnosis}
            if not ok:
                fixed = pipeline.repair(row["text"], trace.goal, diagnosis, plan.explore)
                if fixed is not None:
                    goal, tokens = fixed
                    ok, diagnosis = plan(goal)
                    item["plan"] = {"ok": ok, "diagnosis": diagnosis, "repaired": G.format_goal(goal),
                                    "repair_tokens": tokens}
        results.append(item)
        if on_row:
            on_row(item)
    return summarize(pipeline.name, results), results


def summarize(name, results):
    n = len(results) or 1
    gpt_calls = sum(1 for r in results if any(s["stage"] == "gpt" and "tokens" in s for s in r["stages"]))
    tokens = {k: sum(r["tokens"][k] for r in results) for k in ("input", "output", "cached")}
    graded = [r for r in results if r.get("goal_correct") is not None]
    planned = [r for r in results if "plan" in r]
    by_stage = {}
    for r in results:
        for stage, count in (r.get("tokens_by_stage") or {}).items():
            by_stage[stage] = by_stage.get(stage, 0) + count
    repair_tokens = sum(sum(r["plan"].get("repair_tokens", {}).get(k, 0) for k in ("input", "output"))
                        for r in planned)
    extra = {"goal_accuracy": round(sum(r["goal_correct"] for r in graded) / max(1, len(graded)), 3),
             "keep_violations": sum(r.get("keep_violation", False) for r in results),
             "tokens_by_stage": by_stage}
    if planned:
        extra.update(plan_success=round(sum(r["plan"]["ok"] for r in planned) / len(planned), 3),
                     plan_rows=len(planned), repairs=sum("repaired" in r["plan"] for r in planned),
                     repair_tokens=repair_tokens)
    return {
        "pipeline": name, "rows": len(results),
        **extra,
        "accuracy": round(sum(r["correct"] for r in results) / n, 3),
        "intent_accuracy": round(sum(r["marks"]["intent"] for r in results) / n, 3),
        "risk_accuracy": round(sum(r["correct"] for r in results if r["risk"]) /
                               max(1, sum(r["risk"] for r in results)), 3),
        "gpt_calls": gpt_calls, "tokens": tokens,
        "tokens_per_row": round((tokens["input"] + tokens["output"]) / n, 1),
        "seconds_per_row": round(sum(r["seconds"] for r in results) / n, 3),
        "answered_by": {s: sum(1 for r in results if r["stage"] == s) for s in sorted({r["stage"] for r in results})},
    }


def load_router(models=None):
    from .resources import model_dir
    hf = model_dir(models) / "hf"
    os.environ.setdefault("HF_HOME", str(hf))
    os.environ.setdefault("HF_HUB_DISABLE_XET", "1")
    if (hf / "hub").is_dir():
        os.environ.setdefault("HF_HUB_OFFLINE", "1")
    import torch
    from laya import Router
    torch.set_num_threads(2)
    return Router()


def main(argv=None):
    from .nlu import PIPELINES, build_pipeline
    parser = argparse.ArgumentParser(description="NLU 파이프라인 평가")
    parser.add_argument("--pipelines", default="rules+formalizer,rules+gpt")
    parser.add_argument("--csv", default=None)
    parser.add_argument("--env", default=None, help=".env (OPENAI_API_KEY)")
    parser.add_argument("--model", default=None, help="기본 gpt-4o (또는 OPENAI_MODEL)")
    parser.add_argument("--laya-threshold", type=float, default=0.6)
    parser.add_argument("--json", default=None, help="상세 결과 저장 경로")
    parser.add_argument("--show", choices=("wrong", "all", "none"), default="wrong")
    parser.add_argument("--plan", action="store_true", help="목표를 demo world 에서 A* 로 계획해 보고 실패하면 1회 수정")
    args = parser.parse_args(argv)
    rows = load_rows(args.csv)
    names = [n.strip() for n in args.pipelines.split(",") if n.strip()]
    unknown = set(names) - set(PIPELINES)
    if unknown:
        parser.error(f"알 수 없는 파이프라인 {unknown}. 가능: {PIPELINES}")
    router = load_router() if any("laya" in n for n in names) else None
    plan = PlanCheck() if args.plan else None
    report = {}
    for name in names:
        pipeline = build_pipeline(name, router, args.env, args.model, args.laya_threshold)
        summary, results = evaluate(pipeline, rows, plan=plan)
        report[name] = {"summary": summary, "results": results}
        print(f"\n=== {name} ===")
        print(json.dumps(summary, ensure_ascii=False))
        for r in results:
            wrong = not r["correct"] or r["goal_correct"] is False or not r.get("plan", {"ok": True})["ok"]
            if args.show == "all" or (args.show == "wrong" and wrong):
                bad = [k for k, ok in r["marks"].items() if not ok]
                error = next((s["error"] for s in r["stages"] if "error" in s), "")
                goal = G.format_goal(r["goal"]) if r.get("goal") else "-"
                plan_note = f" 계획={r['plan']}" if "plan" in r else ""
                print(f"  {'O' if not wrong else 'X'} [{r['stage']}] {r['text']!r}\n"
                      f"      의도 {r['parsed'].get('intent')} (틀린 칸: {bad})  목표 {goal}"
                      f"{'' if r['goal_correct'] is not False else '  기대 ' + r['expected_goal']}"
                      f"{'  ⚠ 제외 물품 반환' if r['keep_violation'] else ''}{plan_note} {error}")
    if args.json:
        Path(args.json).write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"\n저장: {args.json}")


if __name__ == "__main__":
    main()
