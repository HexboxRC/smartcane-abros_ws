from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ab_voice'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aarav',
    maintainer_email='aarav@todo.todo',
    description='Voice orchestrator: Whisper STT, GPT intent, TTS, Nav2 navigation',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ab_cane_mvp_node = ab_voice.ab_cane_mvp_node:main',
            'ab_cane_mvp_v2_node = ab_voice.ab_cane_mvp_v2:main',
            'ab_cane_mvp_v3_node = ab_voice.ab_cane_mvp_v3_node:main',
            'ab_cane_mvp_v4_node = ab_voice.ab_cane_mvp_v4_node:main',
            'ab_cane_mvp_v5s_node = ab_voice.ab_cane_mvp_v5s_node:main',
            'ab_cane_mvp_v6s_mt_node = ab_voice.ab_cane_mvp_v6s_mt_node:main',
            'ab_cane_mvp_v7_node = ab_voice.ab_cane_mvp_v7_node:main',
            'ab_cane_mvp_v8e_node = ab_voice.ab_cane_mvp_v8e_node:main',
        ],
    },
)
