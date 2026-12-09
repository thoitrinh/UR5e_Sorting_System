from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'ur5e_simulation'

data_files = [
    ('share/ament_index/resource_index/packages',
     ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
]

for folder in ['launch', 'worlds', 'config', 'models', 'scripts']:
    for file_path in glob(os.path.join(folder, '**', '*'), recursive=True):
        if os.path.isfile(file_path):
            destination = os.path.join(
                'share', package_name, os.path.dirname(file_path)
            )
            data_files.append((destination, [file_path]))

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vothoitrinh',
    maintainer_email='vothoitrinh@todo.todo',
    description='UR5e robotic arm factory simulation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planning_scene_setup = ur5e_simulation.planning_scene_setup:main',
        ],
    },
)
