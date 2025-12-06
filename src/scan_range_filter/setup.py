from setuptools import setup, find_packages

package_name = 'scan_range_filter'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sridharans-1884',
    maintainer_email='sridharans-1884@todo.todo',
    description='ROS2 package for filtering Lidar scan ranges',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'filter_node = scan_range_filter.scan_range_angle_filter_node:main',
        ],
    },
)

