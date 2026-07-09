import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Moritz Schallenberg',
    maintainer_email='schallenbergmoritz@gmail.com',
    description='UWB trilateration + camera point cloud fusion into a map.',
    license='PolyForm-Noncommercial-1.0.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'uwb_ranging_node = navigation.uwb_ranging_node:main',
            'trilateration_node = navigation.trilateration_node:main',
            'map_fusion_node = navigation.map_fusion_node:main',
            'record_anchor_position = navigation.record_anchor_position:main',
        ],
    },
)
