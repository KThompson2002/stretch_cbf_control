from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'stretch_ee_vel_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='KThompson2002',
    maintainer_email='kylezthompson@gmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ee_velocity = stretch_ee_vel_control.ee_velocity:main',
            'ee_tracking_plot = stretch_ee_vel_control.ee_tracking_plot:main',
            'cbf_filter = stretch_ee_vel_control.cbf_filter:main',
            'gripper_tracking_plot = stretch_ee_vel_control.gripper_tracking_plot:main',
        ],
    },
)
