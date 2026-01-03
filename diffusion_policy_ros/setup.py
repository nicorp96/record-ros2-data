from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'diffusion_policy_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ("share/" + package_name + "/launch", glob("launch/*launch.[pxy][yma]*")),
        (
            os.path.join("share", package_name, "config"),
            glob(os.path.join("config", "*.[yaml]*")),
        ),
        (
            os.path.join("share", package_name, "config/state"),
            glob(os.path.join("config/state", "*.[yaml]*")),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rodrigu',
    maintainer_email='rodrigu@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'diffusion_loop = diffusion_policy_ros.diffusion_rew:main',
            'main_run = diffusion_policy_ros.main_run:main'
        ],
    },
)
