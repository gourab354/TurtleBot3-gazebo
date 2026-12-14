from glob import glob
import os
from setuptools import find_packages, setup

package_name = "wall_follower"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="User",
    maintainer_email="user@example.com",
    description="TurtleBot3 obstacle avoidance and right-wall follower with lightweight 2D simulator",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "wall_follower_node = wall_follower.wall_follower_node:main",
            "sim_2d_node = wall_follower.sim_2d_node:main",
            "sim_odom_tf_node = wall_follower.sim_odom_tf_node:main",
            "mapper_3d_node = wall_follower.mapper_3d_node:main",
            "navigator_node = wall_follower.navigator_node:main",
        ],
    },
)
