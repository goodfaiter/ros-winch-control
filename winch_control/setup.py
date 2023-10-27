import os
from glob import glob
from setuptools import setup

package_name = 'winch_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*config.[pxy][yma]*'))),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='max',
    maintainer_email='polzin.max@gmail.com',
    description='Awesome Noodle robot',
    license='Max Polzin, CREATE Lab, EPFL',
    entry_points={
        'console_scripts': [
            'tendon_length_node = winch_control.tendon_length_node:main',
            'tendon_controller_node = winch_control.tendon_controller_node:main',
            'shape_controller_node = winch_control.shape_controller_node:main',
            'terrain_estimation_node = winch_control.terrain_estimation_node:main',
        ],
    },
)
