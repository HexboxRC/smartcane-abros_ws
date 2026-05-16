from setuptools import find_packages, setup

package_name = 'ab_sensors'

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
        'joystick_node = ab_sensors.joystick_node:main',
        'ultrasonic_node = ab_sensors.ultrasonic_node:main',
        'ultrasonic_bridge = ab_sensors.ultrasonic_bridge_node:main',
        'imu_bno085_node = ab_sensors.imu_bno085_node:main',
        'mpu9250_madgwick = ab_sensors.mpu9250_madgwick_node:main',
        'mpu9250_node = ab_sensors.mpu9250_node:main',
        'mpu9250_basic = ab_sensors.mpu9250_basic_node:main',
        'mpu9250_fused = ab_sensors.mpu9250_fused_node:main',
        'mpu9250_marg = ab_sensors.mpu9250_marg_node:main',
        'joystick_node_v2 = ab_sensors.joystick_node_v2:main',


        ],
    },
)
