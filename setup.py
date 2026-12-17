# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'cmd_vel_guard'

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
    maintainer='Kazutoshi Murata',
    maintainer_email='s25c1110wu@chibatech.ac.jp',
    description='Safety filter node for Twist velocity commands',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'cmd_vel_guard = cmd_vel_guard.guard_node:main',
        ],
    },
)
