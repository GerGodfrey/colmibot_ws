import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'colmibot_inspect'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='godfrey',
    maintainer_email='luis-godfrey@hotmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'tof_to_range = colmibot_inspect.tof_to_range:main',
            'safety_stop = colmibot_inspect.safety_stop:main',
            'brake_test = colmibot_inspect.brake_test:main',
            'mode_manager = colmibot_inspect.mode_manager:main',
        ],
    },
)