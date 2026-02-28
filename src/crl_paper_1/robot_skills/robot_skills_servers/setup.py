from glob import glob
from setuptools import setup

package_name = "robot_skills_servers"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="benpkessler",
    maintainer_email="BenPKessler@gmail.com",
    description="ROS 2 action server implementations for robot skill pipelines",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pick_cube_robot_skill_server = robot_skills_servers.pick_cube_robot_skill_server:main",
            "stack_cube_robot_skill_server = robot_skills_servers.stack_cube_robot_skill_server:main",
        ],
    },
)
