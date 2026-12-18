from setuptools import find_packages, setup

package_name = 'vision_person'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/person_fusion.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='raisa',
    maintainer_email='dev@example.com',
    description='Camera + LiDAR fusion for front person detection',
    license='MIT',
    entry_points={'console_scripts': ['person_fusion_node = vision_person.node:main']},
)
