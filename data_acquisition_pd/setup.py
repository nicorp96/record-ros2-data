from setuptools import find_packages, setup
from glob import glob
import os

package_name = "data_acquisition_pd"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*launch.[pxy][yma]*")),
        (
            os.path.join("share", package_name, "config"),
            glob(os.path.join("config", "*.[yaml]*")),
        ),
        ("share/" + package_name + "/utils", glob("utils/*.py")),
    ],
    install_requires=["setuptools", "customtkinter"],
    zip_safe=True,
    maintainer="nrodriguez",
    maintainer_email="nicolas.rodriguez_pena@hm.edu",
    description="TODO: Package description",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "episode_writer = data_acquisition_pd.episode_writer:main",
            "episode_writer_moveit = data_acquisition_pd.episode_writer_moveit:main",
            "teleoperation = data_acquisition_pd.teleoperation:main",
            "joy_to_twist = data_acquisition_pd.joy_to_twist:main",
            "teleop_moveit = data_acquisition_pd.teleop_moveit:main",
            "teleop_direct = data_acquisition_pd.teleop_direct:main",
            "gui = data_acquisition_pd.gui_episode:main",
        ],
    },
)
