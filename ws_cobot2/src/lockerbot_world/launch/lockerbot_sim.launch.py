"""Full simulation: voice -> world (ontology + SPARQL) -> A*/BFS plan -> behavior tree (mock robot).

ros2 launch lockerbot_world lockerbot_sim.launch.py [user:=soeun] [interpreter:=rules+formalizer|rules+gpt|rules+laya+gpt]
     [audio_source:=mic|none] [algorithm:=astar|bfs|naive] [db:=/tmp/lockerbot_demo.sqlite3] [reset_db:=true]
     [fail:=RETURN_ITEM:soeun-key:2] [confirm_plan:=true]

Starts world_state_node, sim_task_manager and dialogue_node. A demo DB (4 team members, stored
items) is created when missing or when reset_db:=true. Nothing moves.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_venv_python():
    origins = (Path(get_package_share_directory("lockerbot_world")).resolve(), Path.cwd().resolve())
    for origin in origins:
        for parent in (origin, *origin.parents, Path.home() / "lockerbot"):
            python = parent / ".venv" / "bin" / "python"
            if python.is_file() and (parent / "models" / "voice").is_dir():
                return str(python)
    return ""


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    db = os.path.expanduser(arg("db"))
    if arg("reset_db").lower() in ("1", "true", "yes") or not os.path.exists(db):
        from lockerbot_world.demo_db import seed
        seed(db, force=True)
    python = arg("python") or os.environ.get("LOCKERBOT_VOICE_PYTHON", "") or find_venv_python() or None
    env = {"PYTHONNOUSERSITE": "1", "PYTHONUNBUFFERED": "1"}
    voice_share = get_package_share_directory("lockerbot_voice")
    voice_params = {"interpreter": arg("interpreter"), "audio_source": arg("audio_source"),
                    "tts_enabled": arg("tts").lower() in ("1", "true", "yes"), "world_user": arg("user")}
    return [
        Node(package="lockerbot_world", executable="world_state_node", name="world_state_node", output="screen",
             prefix=python, additional_env=env, parameters=[{"db_path": db}]),
        Node(package="lockerbot_world", executable="sim_task_manager", name="sim_task_manager", output="screen",
             prefix=python, additional_env=env,
             parameters=[{"db_path": db, "user": arg("user"), "algorithm": arg("algorithm"), "fail": arg("fail"),
                          "confirm_plan": arg("confirm_plan").lower() in ("1", "true", "yes"),
                          "step_seconds": float(arg("step_seconds"))}]),
        Node(package="lockerbot_voice", executable="dialogue_node", name="dialogue_node", output="screen",
             prefix=python, additional_env=env,
             parameters=[os.path.join(voice_share, "config", "voice.yaml"), voice_params]),
    ]


def generate_launch_description():
    args = [("db", "/tmp/lockerbot_demo.sqlite3", "시뮬레이션 DB"), ("reset_db", "false", "true = 데모 DB 새로 만들기"),
            ("user", "soeun", "얼굴 인증 대신 쓸 사용자"), ("interpreter", "rules+formalizer", "rules+formalizer | rules+gpt | rules+laya+gpt"),
            ("audio_source", "mic", "mic | none(텍스트 입력만)"), ("tts", "true", "음성 안내"),
            ("algorithm", "astar", "astar | bfs | naive"), ("fail", "", "실패 주입 예: RETURN_ITEM:soeun-key:2"),
            ("confirm_plan", "true", "계획을 말하고 예/아니요 확인"), ("step_seconds", "0.4", "가짜 동작 1단계 시간"),
            ("python", "", "노드를 실행할 python (기본 저장소 .venv)")]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
                             + [OpaqueFunction(function=_setup)])
