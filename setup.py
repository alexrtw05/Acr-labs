import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'acr_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='kuehnej@ethz.ch',
    description='Group Project of the ACR P&S course',
    license='MIT License',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vis_pp = acr_project.visualization_pp:main',
            'spliner = acr_project.spliner:main',
            'obstacles_detection = acr_project.obstacle_detection:main',
            'obstacles_tracker = acr_project.obstacle_tracker:main'
        ],
    },
)
