from setuptools import find_packages, setup

package_name = 'vision_hand'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/hand.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='raisa',
    maintainer_email='dev@example.com',
    description='Hand classifier for vision_face',
    license='MIT',
    entry_points={'console_scripts': ['hand_node = vision_hand.node:main']},
)
