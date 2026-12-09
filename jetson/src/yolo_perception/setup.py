from setuptools import find_packages, setup

package_name = "yolo_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Jetson",
    maintainer_email="user@example.com",
    description="YOLO11n image inference for ROS 2 Jazzy",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "yolo_node = yolo_perception.yolo_node:main",
        ],
    },
)
