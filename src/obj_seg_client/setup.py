from setuptools import find_packages, setup

package_name = "obj_seg_client"

setup(
    name=package_name,
    version="0.1.0",
    description="HTTP client for object segmentation server",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "requests"],
    zip_safe=True,
    maintainer="CRL",
    maintainer_email="user@todo.todo",
    license="MIT",
    tests_require=["pytest"],
    python_requires=">=3.8",
)
