from setuptools import find_packages, setup

package_name = 'ab_apps'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aarav',
    maintainer_email='aarav@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'motor_lid_us_joy_node = ab_apps.motor_lid_us_joy_node:main',
            'motor_lid_us_joy_node_v2 = ab_apps.motor_lid_us_joy_node_v2:main',
            'notification_node = ab_apps.notification_node:main',
            'fall_detection_node = ab_apps.fall_detection_node:main',
            'fall_detection_v2_node = ab_apps.fall_detection_v2_node:main',
        ],
    },
)
