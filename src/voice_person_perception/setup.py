import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'voice_person_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.npz') + glob('config/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hiep-h',
    maintainer_email='Hiep-h@users.noreply.github.com',
    description='Voice command understanding and person detection for the TB4 delivery robot.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'asr_node = voice_person_perception.asr_node:main',
            'intent_resolver_node = voice_person_perception.intent_resolver_node:main',
            'person_detector_node = voice_person_perception.person_detector_node:main',
            'nav_goal_cmd = voice_person_perception.waypoints:goal_main',
            'webcam_node = voice_person_perception.webcam_node:main',
            'station_marker_gui = voice_person_perception.station_marker_gui:main',
            'map_clean = voice_person_perception.map_clean:main',
            'tts_node = voice_person_perception.tts_node:main',
            'gesture_node = voice_person_perception.gesture_node:main',
            'proxemics_node = voice_person_perception.proxemics_node:main',
            'oakd_person_node = voice_person_perception.oakd_person_node:main',
            'qr_node = voice_person_perception.qr_node:main',
            'item_check_node = voice_person_perception.item_check_node:main',
            'robot_audio = voice_person_perception.robot_audio:main',
        ],
    },
)
