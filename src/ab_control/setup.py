from setuptools import find_packages, setup

package_name = 'ab_control'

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
            'motor_tel_joy_node = ab_control.motor_tel_joy_node:main',
            'motor_cmdvel_motoron = ab_control.motor_cmdvel_motoron:main',
            'cmd_vel_gate = ab_control.cmd_vel_gate:main',
            'joy_to_twist = ab_control.joy_to_twist:main',
            'motor_tel_node = ab_control.motor_tel_node:main',
            'motor_tel_node_v2 = ab_control.motor_tel_node_v2:main',  # <<< NEW
        ],
    },
)
