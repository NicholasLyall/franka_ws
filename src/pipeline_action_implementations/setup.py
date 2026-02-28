from glob import glob
from setuptools import setup

package_name = "pipeline_action_implementations"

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
    maintainer="CRL",
    maintainer_email="user@todo.todo",
    description="ROS2 action server implementations for perception pipeline testing",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "find_cube_server = pipeline_action_implementations.find_cube_server:main",
            "find_cube_server_adjustable = pipeline_action_implementations.find_cube_server_adjustable:main",
            "run_segmentation_server = pipeline_action_implementations.run_segmentation_server:main",
            "run_segmentation_server_adjustable = pipeline_action_implementations.run_segmentation_server_adjustable:main",
        ],
    },
)
