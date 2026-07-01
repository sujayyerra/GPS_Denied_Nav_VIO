from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'vio_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mavrick',
    maintainer_email='sujayyerra@gmail.com',
    description='GPS-denied VIO navigation simulation: PX4 EKF2 optical flow + rangefinder fusion',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gps_kill_node = vio_nav.gps_kill_node:main',
            'vio_mission = vio_nav.vio_mission:main',
        ],
    },
)
