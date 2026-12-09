"""Setup script for the Bad Apple!! ROS 2 Python package.

This file is consumed by ``ament_python_install_package`` from the
``ament_cmake_python`` extension.  The package is built as ``ament_cmake``
so that it is registered in ``AMENT_PREFIX_PATH`` the same way as every
other package in the workspace.
"""

import os

from setuptools import setup

package_name = 'bad_apple_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tatsuki Yano',
    maintainer_email='tatsv@example.com',
    description='Bad Apple!! ASCII art player for ROS 2',
    license='Apache-2.0',
)
