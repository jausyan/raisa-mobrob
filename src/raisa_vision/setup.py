from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'raisa_vision'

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
    maintainer='RAISA Team',
    maintainer_email='raisa@its.ac.id',
    description='Face detection and target-lock publisher for RAISA robot on /face_pose.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'face_pose_node = raisa_vision.face_pose_node:main',
            'calibrate_camera = raisa_vision.calibrate_camera:main',
            'gesture_node = raisa_vision.gesture_node:main',
            'speech_node = raisa_vision.speech_node:main',
        ],
    },
)

