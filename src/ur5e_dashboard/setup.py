from setuptools import setup
from glob import glob
import os

package_name = 'ur5e_dashboard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vothoitrinh',
    maintainer_email='vothoitrinh@todo.todo',
    description='Desktop HMI/SCADA dashboard for the UR5e conveyor sorting simulation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dashboard = ur5e_dashboard.dashboard:main',
        ],
    },
)
