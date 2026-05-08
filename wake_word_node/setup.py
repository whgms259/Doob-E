from setuptools import find_packages, setup

package_name = 'wake_word_node'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    # Bundle the wake-word classifier .pkl alongside the Python package so
    # WakeWordNode's _PACKAGE_DIR/models/doobE.pkl lookup resolves at install.
    # Without this the .pkl never reaches install/ and the node dies on startup.
    package_data={'wake_word_node': ['models/*.pkl']},
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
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
