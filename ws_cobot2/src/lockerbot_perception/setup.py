from glob import glob

from setuptools import find_packages, setup

package_name = "lockerbot_perception"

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
    zip_safe=True,
    maintainer="lockerbot team",
    maintainer_email="seng3340@users.noreply.github.com",
    description="LockerBot perception_node",
    license="UNLICENSED",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        f"perception_node = {package_name}.perception_node:main",
        f"track_card_v5 = {package_name}.track_card_v5:main",
    ]},
)
