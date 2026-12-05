from glob import glob
import os

from setuptools import setup

package_name = "hotpotter_arm"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hotpotter",
    maintainer_email="dev@example.com",
    description="PiPER-X feedback node (read-only) with TF broadcast",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "arm_node = hotpotter_arm.arm_node:main",
            "piper_x_bridge = hotpotter_arm.piper_x_bridge:main",
        ],
    },
)
