from glob import glob

from setuptools import find_packages, setup

package_name = "mrs_control_cbf"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "pydantic>=2", "pyyaml"],
    zip_safe=True,
    maintainer="MRS Ethics Team",
    maintainer_email="team@example.com",
    description="Plan executor: drives the approved plan on the waypoint graph (Module 6, no CBF yet).",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "executor_node = mrs_control_cbf.executor_node:main",
        ],
    },
)
