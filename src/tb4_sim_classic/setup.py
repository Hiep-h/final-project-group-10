from glob import glob

from setuptools import setup

package_name = 'tb4_sim_classic'


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hiep-h',
    maintainer_email='Hiep-h@users.noreply.github.com',
    description='TurtleBot 4 giao hàng trong Gazebo Classic 11 + RViz',
    license='MIT',
    entry_points={'console_scripts': [
        'world_from_map = tb4_sim_classic.world:main',
        'sim_actors = tb4_sim_classic.sim_actors:main',
        'wait_ready = tb4_sim_classic.wait_ready:main',
        'set_start_pose = tb4_sim_classic.set_start_pose:main',
    ]},
)
