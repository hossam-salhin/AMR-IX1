from glob import glob
import os
from setuptools import find_packages, setup

package_name = "amr_dashboard_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")), 
    ],
    install_requires=["setuptools", "paho-mqtt", "PyYAML"],
    zip_safe=True,
    maintainer="Hossam Salhin",
    maintainer_email="hossamsalhinahmed@gmail.com",
    description="Hardware-agnostic ROS 2 to MQTT telemetry bridge and sensor simulators for AMR-IX1.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "telemetry_node = amr_dashboard_bridge.telemetry_node:main",
            "gas_sim_node = amr_dashboard_bridge.gas_sim_node:main",
            "battery_sim_node = amr_dashboard_bridge.battery_sim_node:main",
            "estop_gate_node = amr_dashboard_bridge.estop_gate_node:main",
            "alert_node = amr_dashboard_bridge.alert_node:main",
            "command_node = amr_dashboard_bridge.command_node:main",
        ],
    },
)