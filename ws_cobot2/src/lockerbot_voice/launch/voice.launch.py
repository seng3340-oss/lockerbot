"""ros2 launch lockerbot_voice voice.launch.py [mock_task_manager:=true] [interpreter:=rules+j|rules+neuro|rules+formalizer|rules+gpt|laya|openai|keyword]
     [audio_source:=mic|file|none] [audio_file:=x.wav] [params:=voice.yaml] [python:=/path/to/python]

dialogue_node runs with the voice venv python (default: <lockerbot>/.venv/bin/python when it exists)
and PYTHONNOUSERSITE=1, so packages in ~/.local (e.g. numpy 2.x) do not leak into ROS 2 Jazzy.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_venv_python():
    """<lockerbot>/.venv/bin/python: searched upward from the install and the current folder,
    then ~/lockerbot (default clone location)."""
    origins = (Path(get_package_share_directory("lockerbot_voice")).resolve(), Path.cwd().resolve())
    for origin in origins:
        for parent in (origin, *origin.parents, Path.home() / "lockerbot"):
            python = parent / ".venv" / "bin" / "python"
            if python.is_file() and (parent / "models" / "voice").is_dir():
                return str(python)
    return ""


def _setup(context):
    share = get_package_share_directory("lockerbot_voice")
    arg = lambda name: LaunchConfiguration(name).perform(context)
    params = [arg("params") or os.path.join(share, "config", "voice.yaml")]
    overrides = {name: arg(name) for name in ("interpreter", "audio_source", "audio_file") if arg(name)}
    if overrides:
        params.append(overrides)
    python = arg("python") or os.environ.get("LOCKERBOT_VOICE_PYTHON", "") or find_venv_python()
    env = {"PYTHONNOUSERSITE": "1", "PYTHONUNBUFFERED": "1"}
    nodes = [Node(package="lockerbot_voice", executable="dialogue_node", name="dialogue_node",
                  output="screen", parameters=params, prefix=python or None, additional_env=env)]
    if arg("mock_task_manager").lower() in ("1", "true", "yes"):
        nodes.append(Node(package="lockerbot_voice", executable="mock_task_manager", name="mock_task_manager",
                          output="screen", additional_env=env,
                          parameters=[{"ask_question": arg("mock_ask_question").lower() in ("1", "true", "yes")}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value="", description="dialogue_node 파라미터 yaml"),
        DeclareLaunchArgument("interpreter", default_value="", description="rules+j | rules+neuro | rules+formalizer | rules+gpt | rules+laya+gpt | laya | openai | keyword"),
        DeclareLaunchArgument("audio_source", default_value="", description="mic | file | none"),
        DeclareLaunchArgument("audio_file", default_value="", description="audio_source=file 용 WAV"),
        DeclareLaunchArgument("python", default_value="", description="dialogue_node 를 실행할 python"),
        DeclareLaunchArgument("mock_task_manager", default_value="false",
                              description="true = 로봇 없이 가짜 작업 관리자도 실행"),
        DeclareLaunchArgument("mock_ask_question", default_value="true",
                              description="가짜 작업 관리자가 작업마다 예/아니요 질문을 보냄"),
        OpaqueFunction(function=_setup),
    ])
