from setuptools import find_packages, setup
from glob import glob

package_name = 'autonomous_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/launch', glob('launch/*')),
    ('share/' + package_name + '/config', glob('config/*')),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='berom',
    maintainer_email='berom@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'robot_controller = autonomous_navigation.robot_controller_ej13:main',
        'path_publisher = autonomous_navigation.path_publisher:main',
    ],
},

)
