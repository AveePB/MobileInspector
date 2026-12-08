from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'mobile_inspector_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='ROS 2 Humble CSI camera and YOLO detection package for mobile inspection',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'csi_camera_node = mobile_inspector_vision.csi_camera_node:main',
            'yolo_detector_node = mobile_inspector_vision.yolo_detector_node:main',
        ],
    },
)