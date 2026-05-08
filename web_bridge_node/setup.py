import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'web_bridge_node'

# Static UI assets — index.html / app.js / style.css are bundled with the
# installed package so HTTP server can serve them without colcon-time path tricks.
static_files = glob(os.path.join('web_bridge_node', 'static', '*'))

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'static'), static_files),
    ],
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='박성현',
    maintainer_email='park@todo.todo',
    description='DooB-E web bridge node — HTTP UI + APP_STATE + MJPEG + dialog',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'web_bridge_node = web_bridge_node.web_bridge_node:main',
        ],
    },
)
