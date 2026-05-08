from setuptools import find_packages, setup

package_name = 'telemetry_node'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='doobE team',
    maintainer_email='oyj928092@gmail.com',
    description='DooB-E telemetry node — passive ROS topic recorder to PostgreSQL.',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'telemetry_node = telemetry_node.telemetry_node:main',
        ],
    },
)
