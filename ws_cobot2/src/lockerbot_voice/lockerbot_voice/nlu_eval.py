"""Score NLU pipelines on test/data/utterances.csv (accuracy, GPT tokens, time).

  ros2 run lockerbot_voice evaluate_nlu --pipelines rules+gpt,rules+laya+gpt [--env .env] [--json out.json]

A row is correct when intent matches and every non-empty expected field (scope, include, exclude,
need) matches. Empty expected scope/need is not graded. include/exclude compare as sets.
"""
import argparse
import csv
import json
import os
from pathlib import Path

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


def evaluate(pipeline, rows, on_row=None):
    results = []
    for index, row in enumerate(rows):
        trace = pipeline(row["text"], row["pending"] or None)
        marks = grade(row, trace.parsed)
        item = {"index": index, "text": row["text"], "pending": row["pending"], "risk": row["risk"] == "1",
                "expected": {k: row[k] for k in FIELDS}, "correct": all(marks.values()), "marks": marks,
                **trace.as_dict()}
        results.append(item)
        if on_row:
            on_row(item)
    return summarize(pipeline.name, results), results


def summarize(name, results):
    n = len(results) or 1
    gpt_calls = sum(1 for r in results if any(s["stage"] == "gpt" and "tokens" in s for s in r["stages"]))
    tokens = {k: sum(r["tokens"][k] for r in results) for k in ("input", "output", "cached")}
    return {
        "pipeline": name, "rows": len(results),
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
    parser.add_argument("--pipelines", default="rules+gpt,rules+laya+gpt")
    parser.add_argument("--csv", default=None)
    parser.add_argument("--env", default=None, help=".env (OPENAI_API_KEY)")
    parser.add_argument("--model", default=None, help="기본 gpt-4o (또는 OPENAI_MODEL)")
    parser.add_argument("--laya-threshold", type=float, default=0.6)
    parser.add_argument("--json", default=None, help="상세 결과 저장 경로")
    parser.add_argument("--show", choices=("wrong", "all", "none"), default="wrong")
    args = parser.parse_args(argv)
    rows = load_rows(args.csv)
    names = [n.strip() for n in args.pipelines.split(",") if n.strip()]
    unknown = set(names) - set(PIPELINES)
    if unknown:
        parser.error(f"알 수 없는 파이프라인 {unknown}. 가능: {PIPELINES}")
    router = load_router() if any("laya" in n for n in names) else None
    report = {}
    for name in names:
        pipeline = build_pipeline(name, router, args.env, args.model, args.laya_threshold)
        summary, results = evaluate(pipeline, rows)
        report[name] = {"summary": summary, "results": results}
        print(f"\n=== {name} ===")
        print(json.dumps(summary, ensure_ascii=False))
        for r in results:
            if args.show == "all" or (args.show == "wrong" and not r["correct"]):
                bad = [k for k, ok in r["marks"].items() if not ok]
                error = next((s["error"] for s in r["stages"] if "error" in s), "")
                print(f"  {'O' if r['correct'] else 'X'} [{r['stage']}] {r['text']!r} -> {r['parsed']} "
                      f"(틀린 칸: {bad}) {error}")
    if args.json:
        Path(args.json).write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"\n저장: {args.json}")


if __name__ == "__main__":
    main()
