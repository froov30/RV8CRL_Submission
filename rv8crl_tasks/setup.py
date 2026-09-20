from glob import glob

from setuptools import setup

package_name = "rv8crl_tasks"

setup(
    name=package_name,
    version="0.2.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Dhruv Asarawala",
    maintainer_email="dhruvasarawalatt@gmail.com",
    description="Seeded pick-and-place and conveyor-cell tasks for the RV-8CRL + Robotiq 2F-85.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "pick_place = rv8crl_tasks.pick_place:main",
        "conveyor_cell = rv8crl_tasks.conveyor_cell:main",
    ]},
)
