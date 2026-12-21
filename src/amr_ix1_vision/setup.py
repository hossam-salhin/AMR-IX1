from glob import glob
import os
from setuptools import find_packages, setup

package_name = "amr_ix1_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools", "requests"],
    zip_safe=True,
    maintainer="Hossam Salhin",
    maintainer_email="hossamsalhinahmed@gmail.com",
    description="Hardware-agnostic vision gateway for AMR-IX1 (JPEG relay + AI HTTP Contract v1 client).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_gateway = amr_ix1_vision.vision_gateway:main",
        ],
    },
)
