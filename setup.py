from glob import glob

from setuptools import find_packages, setup


package_name = "elfin5_openteach_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=["elfin5_openteach_teleop", "elfin5_openteach_teleop.*", "oculus_reader", "oculus_reader.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/docs", glob("docs/*.md")),
    ],
    package_data={"oculus_reader": ["APK/teleop-debug.apk"]},
    install_requires=["setuptools", "numpy", "pyzmq"],
    zip_safe=True,
    maintainer="Elfin5 VLA Team",
    maintainer_email="user@example.com",
    description="Quest3 controller teleoperation for Elfin5/PGEA with LeRobot-oriented recording.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "oculus_reader_node = elfin5_openteach_teleop.oculus_reader_node:main",
            "openteach_zmq_receiver_node = elfin5_openteach_teleop.openteach_zmq_receiver_node:main",
            "teleop_node = elfin5_openteach_teleop.teleop_node:main",
            "quest_input_adapter_node = elfin5_openteach_teleop.quest_input_adapter_node:main",
        ],
    },
)
