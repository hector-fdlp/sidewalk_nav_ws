from setuptools import find_packages, setup

package_name = 'robot_perception_sim'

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
    description='Lightweight semantic segmentation and 3D pointcloud projection mocks.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_segmentation_node = robot_perception_sim.camera_segmentation_node:main',
            'semantic_pointcloud_node = robot_perception_sim.semantic_pointcloud_node:main',
        ],
    },
)
