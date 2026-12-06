"""스테이지 능동 관측 오프라인 CLI. 기본/--help/import는 장비·카메라·DB를 열지 않는다.

실물 관측은 Session에 이미 열린 객체를 주입하는 별도 API이며 이 CLI는 이동하지 않는다.
"""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--check-config", action="store_true", help="기존 teaching 운영 영역/후보 설정만 출력")
    mode.add_argument("--demo", choices=("objects", "empty", "missing-depth"), help="합성 RGB-D 시험. 실물 검증 아님")
    mode.add_argument("--replay", type=Path, help="이 CLI가 보관한 세션 원자료를 원 시각의 가상 시계로 재생")
    p.add_argument("--config", type=Path, default=ROOT / "config/lab/stage-observation.json")
    p.add_argument("--teaching", type=Path, default=ROOT / "config/lab/lab-teaching.json")
    p.add_argument("--model-layout", action="store_true", help="기존 모델 생성 함수로 운영 영역 계획. 실물 경계/자세 검증 아님")
    p.add_argument("--output", type=Path, help="새 원자료 디렉터리. 기존 디렉터리 덮어쓰기 금지")
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if not (args.check_config or args.demo or args.replay):
        p.print_help()
        return 0
    # 무동작/--help 경로에서는 NumPy/OpenCV 등도 가져오지 않는다.
    from dataclasses import asdict
    import numpy as np
    from lab_stage_observation.types import Policy, Candidate, Intrinsics
    from lab_stage_observation.config import load_teaching, config_report
    from lab_stage_observation.recording import Writer, Replay, summary, read_frame
    from lab_stage_observation.session import Session
    config = json.loads(args.config.read_text(encoding="utf-8"))
    policy = Policy(**config.get("policy", {}))
    writer = Writer(args.output) if args.output else None
    if args.replay:
        header = json.loads((args.replay / "session.json").read_text(encoding="utf-8"))
        if header["schema"] != "lockerbot-stage-session-v1":
            raise ValueError("지원하지 않는 세션 형식")
        teaching, source = header["teaching"], header["teaching_source"]
        policy = Policy(**header["policy"])
        all_candidates = []
        for spec in header["candidates"]:
            spec = dict(spec)
            spec["camera_pose"] = np.asarray(spec["camera_pose"], float)
            spec["intrinsics"] = Intrinsics(**spec["intrinsics"])
            if spec.get("gripper_mask") is not None:
                spec["gripper_mask"] = np.asarray(spec["gripper_mask"], bool)
            all_candidates.append(Candidate(**spec))
        views = {}
        for path in sorted(args.replay.glob("observation-*.json")):
            data = json.loads(path.read_text(encoding="utf-8"))
            with np.load(path.with_suffix(".npz"), allow_pickle=False) as arrays:
                frames = tuple(read_frame(f, arrays) for f in data["frames"])
            views[data["candidate_id"]] = frames
        base, *candidates = all_candidates
        backend = Replay(tuple(all_candidates), views)
        calibration = np.asarray(header["calibration"], float)
        calibration_source = header["calibration_source"]
    else:
        teaching, source = load_teaching(args.teaching, model_layout=args.model_layout)
        if args.check_config:
            print(json.dumps(config_report(teaching, source, policy, config.get("candidates", ()),
                                           config.get("adaptive"),config.get("gripper_occlusion")), ensure_ascii=False, indent=2))
            return 0
        from lab_stage_observation.demo import make_demo
        base, candidates, backend, calibration = make_demo(teaching, policy, item=args.demo != "empty",
                                                          missing_depth=args.demo == "missing-depth")
        calibration_source = "synthetic identity hand-eye, not hardware calibration"
    if writer:
        def candidate_data(c):
            data = asdict(c)
            data["camera_pose"] = c.camera_pose.tolist()
            data["gripper_mask"] = None if c.gripper_mask is None else c.gripper_mask.tolist()
            return data
        header = {"schema": "lockerbot-stage-session-v1", "teaching": teaching, "teaching_source": source,
                  "policy": vars(policy), "calibration": calibration.tolist(), "calibration_source": calibration_source,
                  "clock_domain": "original monotonic timestamps replayed with a virtual clock; never rebased",
                  "candidates": [candidate_data(c) for c in (base, *candidates)]}
        (writer.directory / "session.json").write_text(json.dumps(header, ensure_ascii=False, indent=2), encoding="utf-8")
    session = Session(teaching, candidates, base, calibration, calibration_source, backend,
                      policy=policy, teaching_source=source, clock=backend.clock, writer=writer)
    result = session.run()
    report = {"verification": "offline replay/synthetic only; no sensor/robot validation", **summary(result, backend.clock())}
    if writer:
        (writer.directory / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if result.status.value == "observation_goal_fulfilled" else 2


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (ValueError, RuntimeError, OSError, KeyError) as error:
        print(f"스테이지 관측 오류: {error}", file=sys.stderr)
        sys.exit(2)
