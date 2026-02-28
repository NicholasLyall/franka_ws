from setuptools import find_packages, setup

setup(
    name="object_segmentation",
    version="0.1.0",
    description="GroundingDINO + SAM2 object segmentation package",
    packages=find_packages(exclude=["test"]),
    include_package_data=True,
    package_data={"": ["../config/default.yaml"]},
    install_requires=[
        "numpy",
        "opencv-python",
        "Pillow",
        "PyYAML",
        "torch",
        "torchvision",
    ],
    python_requires=">=3.8",
)
