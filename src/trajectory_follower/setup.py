import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'trajectory_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Register package with ament index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # Install package.xml
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # Install config files
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        # Install rviz files
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ram2',
    maintainer_email='ram2@todo.todo',
    description='Equation-based trajectory following using Nav2 Controller Server',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_generator = trajectory_follower.trajectory_generator:main',
            'follow_path_client = trajectory_follower.follow_path_client:main',
            'cmd_vel_relay = trajectory_follower.cmd_vel_relay:main',
        ],
    },
)
