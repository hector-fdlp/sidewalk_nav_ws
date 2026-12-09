import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_navigation_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hector-fdlp',
    maintainer_email='hectorfelipdelapena@gmail.com',
    description='Lightweight localization, navigation mocks, URDF, and full architecture launch.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'navsat_transform_node = robot_navigation_sim.navsat_transform_node:main',
            'ekf_local_node = robot_navigation_sim.ekf_local_node:main',
            'ekf_global_node = robot_navigation_sim.ekf_global_node:main',
            'planner_server = robot_navigation_sim.planner_server:main',
            'controller_server = robot_navigation_sim.controller_server:main',
            'bt_navigator = robot_navigation_sim.bt_navigator:main',
        ],
    },
)
