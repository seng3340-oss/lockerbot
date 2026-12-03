import ast
import collections
from datetime import datetime,timezone
import hashlib
import importlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch
import zipfile

work=Path.cwd()
source=work/"LockerBot_Voice_Benchmark_100"
out=work/"LockerBot_Voice_Live_API_Results"
out.mkdir(exist_ok=True)
pkgdir=Path("ws_cobot2/src/lockerbot_voice")
base_file=source/"reproduction/bench100.py"
tree=ast.parse(base_file.read_text())
tree.body=[n for n in tree.body if not (isinstance(n,ast.If) and isinstance(n.test,ast.Compare)
 and isinstance(n.test.left,ast.Name) and n.test.left.id=="__name__")]
shared={"__name__":"benchmark_shared"}
exec(compile(tree,str(base_file),"exec"),shared)
load=shared["read_lines"]
write=shared["write_lines"]
gold=load(source/"targets.jsonl")
manifest=load(source/"audio_manifest.jsonl")
existing=load(source/"per_utterance_results.jsonl")
versions=load(source/"versions.jsonl")
assert len(gold)==len(manifest)==100 and len(existing)==900
assert [r["id"] for r in gold]==[r["id"] for r in manifest]==list(range(1,101))
assert len({x["sha256"] for x in manifest})==100
labels=["original","v2","v3","v4","v5","v6","v7","v8","v9"]
by_version={m["version"]:m for m in versions}
assert set(by_version)==set(labels)
for v in labels:
    assert [r["id"] for r in existing if r["version"]==v]==list(range(1,101))
setting={v:(by_version[v]["endpoint_s"],by_version[v]["source"],by_version[v]["direction"]) for v in labels}
shared["settings"]=setting
package_paths={}
for v in ("v3","v4","v5","v6","v7","v8","v9"):
    if v in {"v4","v5","v6","v7"}:
        p=work/"reconstructed"/v
        shutil.copytree(work/"v8"/pkgdir,p,dirs_exist_ok=True,ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copyfile(source/"version_sources"/(v+"_nlu.py"),p/"lockerbot_voice/nlu.py")
    else:
        p=work/v/pkgdir
    digest=hashlib.sha256((p/"lockerbot_voice/nlu.py").read_bytes()).hexdigest()
    assert digest==by_version[v]["source_sha256"],(v,digest,by_version[v]["source_sha256"])
    package_paths[v]=p
shared["package_paths"]=package_paths
sys.path[:0]=[str(work/"v9"/pkgdir),str(work/"v9/ws_cobot2/src/lockerbot_world"),
             str(work/"v9/ws_cobot2/src/lockerbot_storage")]
from lockerbot_voice import goals as goal_adapter
from lockerbot_storage import Storage
from lockerbot_world.demo_db import D2,seed
from lockerbot_world.world import WorldModel
from lockerbot_world.planner import NoPlan,astar
from lockerbot_world.tasks import TaskRejected,build_problem_from_goals
legacy=shared["keyword_intent"]
legacy_api=shared["legacy_gpt"]
uid="soeun"
kinds={"lip":"soeun-lip","car_key":"soeun-key","earphone":"soeun-earphone","candy_can":"soeun-candy"}
actual_api=bool(os.environ.get("OPENAI_API_KEY","").strip())

class Captured(Exception):
    pass

def setup_db(path):
    db=seed(path)
    Storage(db).register_item(kinds["candy_can"],uid,"사탕통","BELONGING",status="STORED",location=D2,
                             observed_at=datetime.now(timezone.utc))
    w=WorldModel()
    w.load_storage(db)
    assert {r["item"] for r in w.rows("stored_items",user=uid)}==set(kinds.values())|{"soeun-card"}
    return w

def capture_call(f):
    requests=[]
    def only_record(**kw):
        requests.append(kw)
        raise Captured
    with patch.dict(os.environ,{"OPENAI_API_KEY":"benchmark-not-sent"}),patch("openai.OpenAI",return_value=SimpleNamespace(responses=SimpleNamespace(create=only_record))):
        try:
            f()
        except Captured:
            pass
    return requests

def compile_plan(world,g,target):
    included=set(target.get("include",[]))
    excludes=set(target.get("exclude",[]))
    want={kinds[k] for k in (set(kinds)-excludes if target.get("scope")=="ALL" else included)}
    kept={kinds[k] for k in excludes}
    if not g or g["route"]!="TASK":
        return dict(status="no_task_goal",expected=sorted(want),actual=[],excluded=sorted(kept),exclude_violation=False,correct=False)
    try:
        problem,_,_=build_problem_from_goals(world,uid,g)
        plan=astar(problem)
    except (NoPlan,TaskRejected) as err:
        return dict(status="rejected",diagnosis=err.diagnosis,expected=sorted(want),actual=[],
                    excluded=sorted(kept),exclude_violation=False,correct=False)
    moved={step.item for step in plan.steps if step.action in {"RETURN_ITEM","RETURN_BADGE"}}
    return dict(status="planned",expected=sorted(want),actual=sorted(moved),excluded=sorted(kept),
                steps=len(plan.steps),exclude_violation=bool(moved&kept),correct=moved==want)


from concurrent.futures import ThreadPoolExecutor, as_completed
from threading import Condition
from openai import OpenAI

class RateGate:
    """A process-wide rolling budget adjusted to the API rate-limit headers."""
    def __init__(self):
        self.cv=Condition()
        self.events=collections.deque()
        self.requests=50
        self.tokens=24000
        self.total=0
        self.pause_until=0.0
        self.fatal=None

    def acquire(self, units):
        with self.cv:
            while True:
                if self.fatal:
                    return self.fatal
                now=time.monotonic()
                while self.events and self.events[0][0]+60.0<=now:
                    self.total-=self.events.popleft()[1]
                if now>=self.pause_until and len(self.events)<self.requests and (self.total+units<=self.tokens or not self.events):
                    self.events.append((now,units))
                    self.total+=units
                    return None
                waits=[1.0]
                if self.events:
                    waits.append(max(self.events[0][0]+60.0-now,0.05))
                if self.pause_until>now:
                    waits.append(self.pause_until-now)
                self.cv.wait(max(0.05,min(waits)))

    def observe(self, headers, pause=0.0, fatal=None):
        with self.cv:
            if headers:
                for header,field in (("x-ratelimit-limit-requests","requests"),("x-ratelimit-limit-tokens","tokens")):
                    raw=headers.get(header,"")
                    if raw.isdigit() and int(raw)>0:
                        setattr(self,field,max(1,int(int(raw)*0.9)))
            self.pause_until=max(self.pause_until,time.monotonic()+pause) if pause else self.pause_until
            self.fatal=fatal or self.fatal
            self.cv.notify_all()

def interpreter(v,module,world,inventory,state):
    if module is None:
        def legacy_call(text):
            return legacy_api({"employee":"benchmark_user","attendance":"ON_DUTY",
                               "stored":[x["name"] for x in state],"transcript":text})
        return legacy_call
    mode="rules+formalizer" if v=="v9" else "rules+gpt"
    def call(text):
        pipe=module.build_pipeline(mode,model="gpt-4o")
        if v=="v9":
            return pipe(text,explore=lambda q:world.ground(uid,q))
        return pipe(text,items=inventory)
    return call

def make_requests(world,decoded):
    state=world.rows("stored_items",user=uid)
    inventory=[x["kind"] for x in state]
    prepared={}
    for v in labels:
        module=shared["load_module"](v)
        call=interpreter(v,module,world,inventory,state)
        for target,(text,_,_,_) in zip(gold,decoded[setting[v][0]]):
            if not text:
                continue
            captured=capture_call(lambda:call(text))
            assert len(captured)<=1
            if captured:
                prepared[v,target["id"]]=captured[0]
        print("PREPARED",v,sum(key[0]==v for key in prepared),flush=True)
    return prepared

def actual_request(client,gate,payload):
    estimate=shared["tokens"](payload)
    units=estimate+int(payload.get("max_output_tokens") or 0)+20
    tries=[]
    for trial in range(4):
        halted=gate.acquire(units)
        if halted:
            return {"response":None,"attempts":tries,"error":halted}
        start=time.perf_counter()
        try:
            raw=client.responses.with_raw_response.create(**payload)
            elapsed=time.perf_counter()-start
            gate.observe(raw.headers)
            tracks={"http":200,"s":round(elapsed,4)}
            tries.append(tracks)
            return {"response":raw.parse(),"attempts":tries,"error":None}
        except Exception as ex:
            elapsed=time.perf_counter()-start
            http=getattr(ex,"status_code",None)
            code=getattr(ex,"code",None)
            allowed_codes={"rate_limit_exceeded","insufficient_quota","invalid_api_key","model_not_found","context_length_exceeded"}
            tries.append({"http":http,"s":round(elapsed,4),"error":code if code in allowed_codes else type(ex).__name__})
            headers=getattr(getattr(ex,"response",None),"headers",None)
            if http in (401,403) or code in {"insufficient_quota","invalid_api_key"}:
                reason=f"HTTP {http} ({code if code in allowed_codes else 'authentication/billing'})"
                gate.observe(headers,fatal=reason)
                return {"response":None,"attempts":tries,"error":reason}
            if http==429 or http in (500,502,503,504) or type(ex).__name__ in {"APIConnectionError","APITimeoutError"}:
                try:
                    retry=float(headers.get("retry-after","0")) if headers else 0.0
                except ValueError:
                    retry=0.0
                gate.observe(headers,pause=min(75,max(retry,2**(trial+1))))
                if trial<3:
                    continue
            return {"response":None,"attempts":tries,"error":f"HTTP {http}" if http else type(ex).__name__}
    raise AssertionError("Request attempt limit reached without a result")

def save_receipt(path,key,record):
    response=record.get("response")
    usage=getattr(response,"usage",None)
    detail=getattr(usage,"input_tokens_details",None)
    snapshot=None if response is None else {
        "status":response.status,"model":response.model,"output_text":response.output_text,
        "usage":None if usage is None else {"input_tokens":usage.input_tokens,
          "output_tokens":usage.output_tokens,"cached_tokens":getattr(detail,"cached_tokens",None)},
    }
    with path.open("a",encoding="utf-8") as f:
        f.write(json.dumps({"version":key[0],"id":key[1],"response":snapshot,
                            "attempts":record["attempts"],"error":record["error"]},ensure_ascii=False)+"\n")


def run_requests(prepared):
    client=OpenAI(api_key=os.environ["OPENAI_API_KEY"],timeout=22.0,max_retries=0)
    gate=RateGate()
    paired=list(prepared.items())
    if not paired:
        return {}
    results={}
    checkpoint=out/"api_responses_checkpoint.jsonl"
    checkpoint.write_text("")
    first,payload=paired.pop(0)
    results[first]=actual_request(client,gate,payload)
    save_receipt(checkpoint,first,results[first])
    print("API_PREFLIGHT",json.dumps({"job":first,"success":results[first]["response"] is not None,
                                     "status":results[first]["error"],"rpm_budget":gate.requests,
                                     "tpm_budget":gate.tokens,"scheduled":len(prepared)}),flush=True)
    if gate.fatal:
        return results
    with ThreadPoolExecutor(max_workers=9) as workers:
        tasks={workers.submit(actual_request,client,gate,request):key for key,request in paired}
        for task in as_completed(tasks):
            key=tasks[task]
            results[key]=task.result()
            save_receipt(checkpoint,key,results[key])
            if len(results)%25==0 or len(results)==len(prepared):
                print("API_PROGRESS",len(results),len(prepared),flush=True)
    return results

def parse_live_result(call,text,request):
    response=request.get("response") if request else None
    def replay(**payload):
        if response is None:
            raise Captured("API response unavailable")
        return response
    with patch.dict(os.environ,{"OPENAI_API_KEY":"already-sent-via-benchmark"}),patch(
         "openai.OpenAI",return_value=SimpleNamespace(responses=SimpleNamespace(create=replay))):
        return call(text)

def grade_all(world,decoded,prepared,receipts):
    state=world.rows("stored_items",user=uid)
    inventory=[x["kind"] for x in state]
    overall={}
    full=[]
    for v in labels:
        module=shared["load_module"](v)
        call=interpreter(v,module,world,inventory,state)
        offline=module.build_pipeline("rules") if module else None
        details=[]
        for target,(text,end,last,stt_ms) in zip(gold,decoded[setting[v][0]]):
            key=(v,target["id"])
            sent=receipts.get(key)
            response=sent.get("response") if sent else None
            status=("no-transcript" if not text else "api-completed" if response and response.status=="completed"
                    else "api-incomplete" if response else "api-error" if sent else "api-not-run" if key in prepared else "local")
            goal=None
            local_time=None
            if not text:
                parsed,stage={"intent":"NO_TRANSCRIPT"},"no_final_transcript"
            else:
                begin=time.perf_counter_ns()
                if module is None:
                    parsed,stage=({"intent":legacy(text)},"legacy_keywords")
                else:
                    fallback=offline(text)
                    parsed,stage,goal=fallback.parsed,fallback.stage,getattr(fallback,"goal",None)
                local_time=(time.perf_counter_ns()-begin)/1e6
                if key in prepared and response is not None:
                    try:
                        trace=parse_live_result(call,text,sent)
                        if module is None:
                            parsed,stage=trace,"gpt"
                        else:
                            parsed,stage,goal=trace.parsed,trace.stage,getattr(trace,"goal",None)
                            if stage not in {"gpt","formalizer"} and status=="api-completed":
                                status="api-response-parse-fallback"
                    except Exception:
                        status="api-response-parse-fallback"
            ok,failed=shared["matched"](parsed,target["target_command"])
            a,b=shared["characters"](target["target_transcript"]),shared["characters"](text)
            plan=None
            if target["category"]=="물품 범위":
                if goal is None and text:
                    goal=goal_adapter.from_intent(parsed)
                plan=compile_plan(world,goal,target["target_command"])
            usage=getattr(response,"usage",None)
            attempts=sent["attempts"] if sent else []
            details.append(dict(version=v,id=target["id"],category=target["category"],input_wav=target["wav"],
                input_sha256=manifest[target["id"]-1]["sha256"],input_script=target["input_script"],
                target_transcript=target["target_transcript"],target_command=target["target_command"],
                output_transcript=text,unconfirmed_partial=last if end is None else None,output_command=parsed,
                output_goal=goal,stage=stage,command_correct=ok,mismatched_fields=failed,
                transcript_exact=bool(text) and a==b,char_errors=shared["char_edit"](a,b),target_chars=len(a),
                confirm_s=end,stt_cpu_ms=stt_ms,nlu_local_ms=local_time,gpt_requests_estimated=int(key in prepared),
                gpt_input_tokens_estimated=shared["tokens"](prepared[key]) if key in prepared else 0,
                api_status=status,api_attempts=attempts,api_error=sent["error"] if sent else None,
                gpt_requests_actual=len(attempts),gpt_model=getattr(response,"model",None),
                gpt_input_tokens_actual=getattr(usage,"input_tokens",None),
                gpt_output_tokens_actual=getattr(usage,"output_tokens",None),
                gpt_response_s_actual=attempts[-1]["s"] if response and attempts else None,plan=plan))
        full.extend(details)
        s=shared["summarize"](v,details)
        actual=[r for r in details if r["api_status"]=="api-completed"]
        times=[r["gpt_response_s_actual"] for r in actual if r["gpt_response_s_actual"] is not None]
        plans=[r["plan"] for r in details if r["plan"]]
        assert len(plans)==10
        s.update(api_completed=len(actual),api_failed=sum(r["api_status"] not in ("local","no-transcript","api-completed") for r in details),
                 api_attempts=sum(r["gpt_requests_actual"] for r in details),
                 gpt_actual_input=sum(r["gpt_input_tokens_actual"] or 0 for r in details),
                 gpt_actual_output=sum(r["gpt_output_tokens_actual"] or 0 for r in details),
                 gpt_actual_response_mean_s=round(shared["statistics"].mean(times),3) if times else None,
                 gpt_actual_response_p95_s=round(float(shared["np"].percentile(times,95)),3) if times else None,
                 plan_generated=sum(r["status"]=="planned" for r in plans),plan_correct=sum(r["correct"] for r in plans),
                 plan_excluded_errors=sum(r["exclude_violation"] for r in plans))
        overall[v]=s
        condensed={k:s[k] for k in ("correct","transcript_exact","confirm_mean_s","valid_latency_n",
            "gpt_requests","api_completed","api_failed","api_attempts","gpt_actual_input","gpt_actual_output",
            "gpt_actual_response_mean_s","gpt_actual_response_p95_s","plan_generated","plan_correct","plan_excluded_errors")}
        print("LIVE_METRICS",v,json.dumps(condensed,separators=(",",":")),flush=True)
    return overall,full

def run():
    if not actual_api:
        raise SystemExit("OPENAI_API_KEY is unavailable to this workflow.")
    waves=[shared["load_wav"](r) for r in manifest]
    decoded={}
    for value in (0.6,1.5):
        rec=shared["recognizer"](value)
        shared["transcribe"](rec,waves[0])
        decoded[value]=[shared["transcribe"](rec,x) for x in waves]
        print("WAV transcribed",value,len(decoded[value]),flush=True)
    with tempfile.TemporaryDirectory() as tmp:
        world=setup_db(Path(tmp)/"benchmark.sqlite3")
        prepared=make_requests(world,decoded)
        receipts=run_requests(prepared)
        overall,full=grade_all(world,decoded,prepared,receipts)
    assert len(full)==900 and len({(r["version"],r["id"]) for r in full})==900
    write(out/"per_utterance_results.jsonl",full)
    (out/"version_summary.json").write_text(json.dumps(overall,ensure_ascii=False,indent=2)+"\n")
    for filename in ("targets.jsonl","audio_manifest.jsonl","versions.jsonl"):
        shutil.copyfile(source/filename,out/filename)
    lines=["# LockerBot 100-utterance live API comparison","",
           "9 versions, 100 identical WAVs per version. Commands are graded on intent plus required slots.",
           "Grounding uses a shared synthetic SQLite inventory. API response latency is the successful HTTP request duration, excluding queue wait.",
           "A failed or incomplete API response can fall back to local interpretation. Reported API counts include retry attempts.","",
           "| Version | Correct / 100 | STT mean | API complete / attempted | API incomplete or failed | Input tokens | Output tokens | API mean / p95 | Item plans correct / 10 | Excluded-item errors |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for v,s in overall.items():
        a=s["gpt_actual_response_mean_s"]
        b=s["gpt_actual_response_p95_s"]
        api=f"{a:.3f} / {b:.3f}s" if a is not None else "n/a"
        lines.append(f"| {v} | {s['correct']} | {s['confirm_mean_s']:.3f}s | {s['api_completed']} / {s['api_attempts']} | {s['api_failed']} | {s['gpt_actual_input']:,} | {s['gpt_actual_output']:,} | {api} | {s['plan_correct']} | {s['plan_excluded_errors']} |")
    report="\n".join(lines)+"\n"
    (out/"README.md").write_text(report)
    step_summary=os.environ.get("GITHUB_STEP_SUMMARY")
    if step_summary:
        with open(step_summary,"a") as f: f.write(report)
    errors=sum(s["api_failed"] for s in overall.values())
    print("LIVE_DONE",json.dumps({"rows":len(full),"api_cases":len(prepared),"errors":errors,
                                  "attempts":sum(s["api_attempts"] for s in overall.values())}),flush=True)
    if errors:
        raise SystemExit("Benchmark finished with API cases that require review.")

if __name__=="__main__":
    run()
