import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'uav_nav'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'numpy', 'pyyaml'],
    zip_safe=True,
    maintainer='Вітів Анастасія',
    maintainer_email='vitiv.tuska@gmail.com',
    description='Autonomous UAV navigation (Variant 29)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = uav_nav.mission_node:main',
            'obstacle_spawner = uav_nav.obstacle_spawner:main',
            'system_check = uav_nav.system_check:main',
        ],
    },
)
