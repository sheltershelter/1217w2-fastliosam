import os
from glob import glob
from setuptools import setup

package_name = "deta100_ins"

setup(
    name=package_name,
    version="1.0.2",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dt",
    maintainer_email="dt@example.com",
    description="DETA100 惯导(经 GCAN-212 网关)接入 ROS2",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "deta100_ins = deta100_ins.cli:main",
            "deta100_ins_node = deta100_ins.cli:entry_node",
            "deta100_ins_record = deta100_ins.cli:entry_record",
            "deta100_ins_raw = deta100_ins.cli:entry_raw",
            "deta100_ins_check = deta100_ins.cli:entry_check",
            "deta100_ins_dump = deta100_ins.cli:entry_dump",
            "deta100_ins_survey = deta100_ins.cli:entry_survey",
            "deta100_ins_selftest = deta100_ins.cli:entry_selftest",
        ],
    },
)
