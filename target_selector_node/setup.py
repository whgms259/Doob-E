from setuptools import find_packages, setup

package_name = 'target_selector_node'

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
    maintainer='성선규',
    maintainer_email='sunq0726@gmail.com',
    description='DooB-E target selector — command×vision matching → target_candidate / sort_task',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'target_selector_node = target_selector_node.target_selector_node:main',
        ],
    },
)
