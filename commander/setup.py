import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'commander'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'deap'],
    zip_safe=True,
    maintainer='Dein Name',
    maintainer_email='you@example.com',
    description='PID Regelungsskripte fuer das Inverse Pendel',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pid_command = commander.pid_command:main',
            'optimize_pid = commander.optimize_pid:main',
        ],
    },
)
