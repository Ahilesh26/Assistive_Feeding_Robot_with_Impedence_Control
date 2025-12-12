import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'feeding_trajectory'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include config files (Note: they are inside the python package folder)
        (os.path.join('share', package_name, 'config'), 
            glob('feeding_trajectory/config/*.yaml')),
        # Include launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Include world files
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        # Include PlotJuggler layout
        (os.path.join('share', package_name, 'config'),
            glob('feeding_trajectory/config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='specter',
    maintainer_email='specter@northeastern.edu',
    description='Assistive Feeding Robot with Impedance Control',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # The Scene Manager (Phase 1)
            'planning_scene_manager = feeding_trajectory.controllers.planning_scene_manager:main',
            # The Main Monitored Node (Phase 2)
            'monitored_feeding = feeding_trajectory.monitored_feeding_motion:main',
        ],
    },
)