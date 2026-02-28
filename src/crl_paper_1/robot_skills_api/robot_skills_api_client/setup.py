from setuptools import find_packages, setup

package_name = "robot_skills_api_client"

setup(
    name=package_name,
    version="0.1.0",
    description="Pure Python HTTP client for robot skills API",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "requests"],
    zip_safe=True,
    maintainer="benpkessler",
    maintainer_email="BenPKessler@gmail.com",
    license="Apache-2.0",
    tests_require=["pytest"],
    python_requires=">=3.8",
)
