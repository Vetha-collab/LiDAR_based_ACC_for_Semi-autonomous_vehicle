from setuptools import setup

package_name = 'pwm_i2c_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sridharan',
    maintainer_email='',
    description='Lidar scan filtering + clustering',
    entry_points={
        'console_scripts': [
            'pwm_from_scan = pwm_i2c_controller.pwm_from_scan:main'
        ],
    },
)
