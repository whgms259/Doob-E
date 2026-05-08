import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'doobe_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='성선규',
    maintainer_email='sunq0726@gmail.com',
    description='DooB-E 6-node bringup launch + integration smoke tests',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'smoke_test = doobe_bringup.smoke_test:main',
            'robot_home = doobe_bringup.robot_home:main',
        ],
    },
)
