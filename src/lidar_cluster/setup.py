from setuptools import setup
import os
from glob import glob

package_name = 'lidar_cluster'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sridharan',
    maintainer_email='',
    description='Lidar scan filtering + clustering',
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name, ['package.xml']),
    ],
    entry_points={
        'console_scripts': [
            'scan_cluster = lidar_cluster.scan_cluster:main'
        ],
    },
)

