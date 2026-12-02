from glob import glob

from setuptools import find_packages, setup

package_name = "lockerbot_world"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*")),
        (f"share/{package_name}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="lockerbot team",
    maintainer_email="seng3340@users.noreply.github.com",
    description="LockerBot world model, SPARQL queries, planner and behavior tree",
    license="UNLICENSED",
    entry_points={"console_scripts": [
        f"world_state_node = {package_name}.world_state_node:main",
        f"seed_demo_db = {package_name}.demo_db:main",
        f"sim_task_manager = {package_name}.sim_task_manager:main",
    ]},
)
