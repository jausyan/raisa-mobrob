from setuptools import find_packages, setup

package_name = 'raisa_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', ['raisa_web/web/admin.html', 'raisa_web/web/kiosk.html', 'raisa_web/web/logo-its-biru.png', 'raisa_web/web/logo-its-putih.png', 'raisa_web/web/logo-ce.png', 'raisa_web/web/its.woff']),
        ('share/' + package_name + '/config', ['config/web.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['raisa_web = raisa_web.node:main']},
)
