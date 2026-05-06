# v1.1 | 2026.05.06 | gz_gripper executable 등록
from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'doobe_gazebo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yun',
    maintainer_email='oyj928092@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gz_camera_relay  = doobe_gazebo.gz_camera_relay:main',
            'gz_task_executor = doobe_gazebo.gz_task_executor:main',
            'gz_gripper       = doobe_gazebo.gz_gripper:main',
        ],
    },
)
