from glob import glob
import os

from setuptools import setup

package_name = "vehicle_config"

vehicle_files = {}
for f in glob("vehicles/**/*.yaml", recursive=True):
    vehicle_files.setdefault(os.path.join("share", package_name, os.path.dirname(f)), []).append(f)

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "node_params.yaml"]),
        *vehicle_files.items(),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Alex Bradbury",
    maintainer_email="team@qutmotorsport.com",
    description="Per car parameters, picked with QUTMS_VEHICLE",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "show = vehicle_config.cli:main",
        ],
    },
)
