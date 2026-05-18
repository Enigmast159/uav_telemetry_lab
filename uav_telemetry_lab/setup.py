from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'uav_telemetry_lab'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lab_author',
    maintainer_email='lab@example.com',
    description='Laboratory package for processing UAV telemetry in ROS 2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'telemetry_processor = uav_telemetry_lab.nodes.telemetry_processor:main',
        ],
    },
)
