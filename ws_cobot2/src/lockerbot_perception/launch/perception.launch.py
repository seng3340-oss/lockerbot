"""ros2 launch lockerbot_perception perception.launch.py [mock:=true] [params:=/path/perception.yaml]
     [show_window:=true] [idle_detect:=card|item|face|none] [preview_fps:=15]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    share = get_package_share_directory("lockerbot_perception")
    mock = LaunchConfiguration("mock").perform(context).lower() in ("1", "true", "yes")
    params = LaunchConfiguration("params").perform(context) or os.path.join(share, "config", "perception.yaml")
    files = [params]
    extra = {}
    for name, cast in (("show_window", lambda v: v.lower() in ("1", "true", "yes")),
                       ("idle_detect", str), ("preview_fps", float)):
        v = LaunchConfiguration(name).perform(context)
        if v != "":
            extra[name] = cast(v)
    if mock:
        files.append(os.path.join(share, "config", "mock.yaml"))
        extra["identities_file"] = os.path.join(share, "config", "identities.yaml")
    return [Node(package="lockerbot_perception", executable="perception_node", name="perception_node",
                 output="screen", parameters=files + ([extra] if extra else []))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mock", default_value="false", description="카메라/모델 없이 가짜 결과"),
        DeclareLaunchArgument("params", default_value="", description="파라미터 yaml 경로"),
        DeclareLaunchArgument("show_window", default_value="", description="true = OpenCV 창으로 실시간 영상"),
        DeclareLaunchArgument("idle_detect", default_value="", description="쉴 때 미리보기 모델: card|item|face|none"),
        DeclareLaunchArgument("preview_fps", default_value="", description="디버그 영상 fps"),
        OpaqueFunction(function=_setup),
    ])
