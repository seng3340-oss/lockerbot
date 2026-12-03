from glob import glob

from setuptools import find_packages, setup

package_name = "lockerbot_voice"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=[package_name, f"{package_name}.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "requirements.txt"]),
        (f"share/{package_name}/config", glob("config/*")),
        (f"share/{package_name}/launch", glob("launch/*.py")),
        (f"share/{package_name}/test/data", glob("test/data/*.csv")),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="lockerbot team",
    maintainer_email="seng3340@users.noreply.github.com",
    description="LockerBot dialogue_node (wake word + STT + intent + TTS)",
    license="UNLICENSED",
    entry_points={"console_scripts": [
        f"dialogue_node = {package_name}.dialogue_node:main",
        f"mock_task_manager = {package_name}.mock_task_manager:main",
        f"evaluate_nlu = {package_name}.nlu_eval:main",
    ]},
)
