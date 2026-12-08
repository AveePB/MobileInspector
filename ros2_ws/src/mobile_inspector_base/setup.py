import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mobile_inspector_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AveePB',
    maintainer_email='todo@todo.todo',
    description='Lean driver for the Cobra Flex base.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cobra_flex_driver_node = mobile_inspector_base.cobra_flex_driver_node:main',
        ],
    },
)
