from setuptools import find_packages, setup

package_name = 'doobe_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/sim_m0609.launch.py',
            'launch/dsr_gz_headless.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='rokey@todo.todo',
    description='Gazebo simulation launch for doobE (M0609 headless)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [],
    },
)
