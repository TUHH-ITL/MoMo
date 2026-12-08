from glob import glob
import os
from setuptools import find_packages, setup

package_name = "manipulation"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob(os.path.join("launch", "*"))),
        (os.path.join("share", package_name, "config"), glob(os.path.join("config", "*"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="itlbot2",
    maintainer_email="itlbot2@example.com",
    description=(
        "mission_control feature node bridging the standalone grasp_bridge "
        "xArm6 pick-and-place pipeline (~/grasp_ws) into the state machine"
    ),
    license="TODO: License declaration",
    extras_require={
        "test": ["pytest", "pytest-cov"],
    },
    entry_points={
        "console_scripts": ["manipulation = manipulation.manipulation_node:main"],
    },
)
