from glob import glob

from setuptools import setup

package_name = "hotpotter_calib_web"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/web", glob("hotpotter_calib_web/web/*")),
    ],
    package_data={package_name: ["web/*"]},
    include_package_data=True,
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="hotpotter",
    maintainer_email="dev@example.com",
    description="Hand-eye calibration web console",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "calib_web = hotpotter_calib_web.calib_web_node:main",
        ],
    },
)
