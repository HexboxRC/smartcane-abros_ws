from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ab_object_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'),
            glob('models/*')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aarav',
    maintainer_email='aarav@todo.todo',
    description='MobileNetSSD object detection node for smart cane',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector_node = ab_object_detection.detector_node:main',
            'detector_node_v2 = ab_object_detection.detector_node_v2:main',
            'detector_yolo8n_node = ab_object_detection.detector_yolo8n_node:main',
        ],
    },
)
