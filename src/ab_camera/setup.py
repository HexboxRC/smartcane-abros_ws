from setuptools import setup
from glob import glob
import os

package_name = 'ab_camera'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],                 # installs ab_camera/ (python pkg)
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aarav',
    maintainer_email='you@example.com',
    description='UVC camera launcher for NavCane',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # no python executables needed for this package
        ],
    },
)
