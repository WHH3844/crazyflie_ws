from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'crazyflie_bi_apf_rrt'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.rviz')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Crazyswarm2 user',
    maintainer_email='user@todo.todo',
    description=(
        'Paper-inspired BI-APF-RRT static-obstacle missions for single '
        'Crazyflie and formations.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stop_single = crazyflie_bi_apf_rrt.entrypoints:stop_single',
            'stop_multi = crazyflie_bi_apf_rrt.entrypoints:stop_multi',
            'avoid_single = crazyflie_bi_apf_rrt.entrypoints:avoid_single',
            'avoid_multi = crazyflie_bi_apf_rrt.entrypoints:avoid_multi',
        ],
    },
)
