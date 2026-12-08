import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mobile_inspector_peripherals'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AveePB',
    maintainer_email='todo@todo.todo',
    description='On-demand node for the peripherals controller.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'peripherals_node = mobile_inspector_peripherals.peripherals_node:main',
        ],
    },
)
