from setuptools import setup

setup(
    name="lockerbot_return_selection",
    version="0.1.0",
    packages=["lockerbot_return_selection"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/lockerbot_return_selection"]),
        ("share/lockerbot_return_selection", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    python_requires=">=3.10",
    maintainer="lockerbot team",
    maintainer_email="seng3340@users.noreply.github.com",
    description="Guarded item transfer and disabled-by-default ExecuteRobotStep server",
    license="UNLICENSED",
    entry_points={"console_scripts": [
        "robot_executor_node = lockerbot_return_selection.robot_executor_node:main",
    ]},
)
