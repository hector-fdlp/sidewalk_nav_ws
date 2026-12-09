from setuptools import find_packages, setup

package_name = 'robot_sensors_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hector-fdlp',
    maintainer_email='hectorfelipdelapena@gmail.com',
    description='Lightweight mock sensor publishers for sidewalk-prioritized autonomous navigation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lidar_node = robot_sensors_sim.lidar_node:main',
            'gnss_node = robot_sensors_sim.gnss_node:main',
            'imu_node = robot_sensors_sim.imu_node:main',
            'wheel_encoders_node = robot_sensors_sim.wheel_encoders_node:main',
            'camera_3d_node = robot_sensors_sim.camera_3d_node:main',
        ],
    },
)
