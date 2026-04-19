import os
from setuptools import find_packages, setup
from glob import glob

package_name = 'lab6'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nimholz',
    maintainer_email='nimholz@ethz.ch',
    description='Lab6 of the ACR P&S course',
    license='MIT License',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mod_pp = lab6.modified_pp:main',
            'mod_pp_sol = lab6.modified_pp_solution:main',
            'spliner = lab6.spliner:main',
            'spliner_sol = lab6.spliner_solution:main',
        ],
    },
)
