from setuptools import find_packages, setup

package_name = 'wake_word_node'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={
        package_name: ['models/*.pkl', 'models/*.onnx'],
    },
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='옥윤정',
    maintainer_email='yun@todo.todo',
    description='DooB-E wake word detection + command audio capture node',
    license='TODO',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'wake_word_node = wake_word_node.wake_word_node:main',
        ],
    },
)
