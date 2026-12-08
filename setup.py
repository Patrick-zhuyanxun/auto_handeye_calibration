# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
from glob import glob

from setuptools import find_packages, setup

package_name = "auto_handeye_calibration"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "README.md", "README.zh-TW.md", "LICENSE", "NOTICE"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/rviz", glob("rviz/*.rviz")),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    author="Patrick-zhu",
    author_email="patrickzhu616@gmail.com",
    maintainer="Patrick-zhu",
    maintainer_email="patrickzhu616@gmail.com",
    description="Automatic hand-eye calibration for MoveIt 2 arms: pose sampling with RViz preview, "
    "safe execution, built-in fiducial detector and hand-eye solver (PyQt5 GUI + CLI).",
    license="Apache-2.0",
    classifiers=["License :: OSI Approved :: Apache Software License"],
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "calibration_gui = auto_handeye_calibration.gui:main",
            "calibration_cli = auto_handeye_calibration.cli:main",
            "fiducial_detector = auto_handeye_calibration.fiducial_node:main",
            "calibration_publisher = auto_handeye_calibration.calibration_publisher:main",
            "generate_board = auto_handeye_calibration.board_generator:main",
        ],
    },
)
