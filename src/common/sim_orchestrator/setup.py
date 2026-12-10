from glob import glob

from setuptools import setup

package_name = "sim_orchestrator"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    package_data={package_name: ["index.html"]},
    include_package_data=True,
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="QUT Motorsport",
    maintainer_email="team@qutmotorsport.com",
    description="Browser page to start, restart and disturb vehicle dynamics sim runs",
    license="MIT",
    entry_points={"console_scripts": ["orchestrator = sim_orchestrator.orchestrator:main"]},
)
