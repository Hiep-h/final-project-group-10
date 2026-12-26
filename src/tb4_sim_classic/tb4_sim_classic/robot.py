"""TurtleBot 4 URDF for Gazebo Classic (no ROS node here).

turtlebot4_description is written for the newer Gazebo: its lidar has only a placeholder
plugin in the 'classic' branch and its camera is a sensor type Classic does not know.
classic_urdf() takes the URDF made with gazebo:=classic and
- gives the lidar a plugin that publishes sensor_msgs/LaserScan on /scan,
- lowers the lidar rate (62 Hz is more than Nav2 needs and slows a laptop down),
- drops the camera sensor (sim_people reports the people instead),
- merges the tower (standoffs, plates, camera frames) and the caster into the base and
  evens out a few masses: with the original numbers Classic's physics blows up (the
  robot's pose becomes NaN) or the robot rocks and turns by itself,
- puts the caster level with the wheels: 2 mm lower, the robot leans back by 1 degree and
  the lidar's rear beams hit the floor, a wall that is not there,
- gives the shell, the tower and the lidar the colours of their meshes back: the URDF paints
  them for the newer Gazebo, and without an ambient colour Classic shows that as flat grey,
- replaces the collision meshes (shell, bumper) by cylinders: gzserver segfaults when the
  CPU lidar's rays are tested against them.
Installed files are not touched.
"""

import subprocess
import xml.etree.ElementTree as ET


def run_xacro(xacro_file, namespace=''):
    return subprocess.run(
        ['xacro', xacro_file, 'gazebo:=classic', f'namespace:={namespace}'],
        check=True, capture_output=True, text=True).stdout


def classic_urdf(urdf, scan_rate=10.0, scan_samples=360):
    root = ET.fromstring(urdf)
    lidars = 0
    for block in root.iter('gazebo'):
        for sensor in list(block.findall('sensor')):
            if sensor.get('type') == 'rgbd_camera':
                block.remove(sensor)
            elif sensor.get('name') == 'rplidar':
                _lidar(sensor, scan_rate, scan_samples)
                lidars += 1
    _simple_collisions(root)
    _steady_masses(root)
    _level(root)
    _merge_tower(root)
    _own_colours(root)
    if lidars != 1:
        raise ValueError(f'URDF TurtleBot 4 có {lidars} lidar "rplidar", cần đúng 1')
    return ET.tostring(root, encoding='unicode')


# link -> (radius, length, x, z) of the cylinder used instead of its collision mesh; the
# bumper's reaches as far forward as the real one, so it still touches first
SIMPLE_COLLISIONS = {'shell_link': (0.115, 0.053, -0.02, 0.027),
                     'bumper': (0.168, 0.06, 0.003, 0.015)}


def _simple_collisions(root):
    for link in root.findall('link'):
        for collision in link.findall('collision'):
            geometry = collision.find('geometry')
            if geometry.find('mesh') is None:
                continue
            radius, length, x, z = SIMPLE_COLLISIONS[link.get('name')]
            geometry.clear()
            ET.SubElement(geometry, 'cylinder', radius=str(radius), length=str(length))
            for origin in collision.findall('origin'):
                collision.remove(origin)
            ET.SubElement(collision, 'origin', xyz=f'{x} 0 {z}', rpy='0 0 0')


def _level(root):
    """The caster's lowest point at the height of the wheels' lowest point."""
    def height(joint):
        return root.find(f"joint[@name='{joint}']/origin")

    def radius(link, shape):
        return float(root.find(f"link[@name='{link}']/collision/geometry/{shape}").get('radius'))

    wheel_z = float(height('wheel_drop_left_joint').get('xyz').split()[2])
    floor = wheel_z - radius('left_wheel', 'cylinder')
    caster = height('front_caster_joint')
    x, y, _ = caster.get('xyz').split()
    caster.set('xyz', f"{x} {y} {floor + radius('front_caster_link', 'sphere'):.5f}")


def _merge_tower(root):
    """Everything on top of the Create 3 becomes one body with it."""
    child_of = {}
    for joint in root.findall('joint'):
        child_of.setdefault(joint.find('parent').get('link'), []).append(
            (joint.get('name'), joint.find('child').get('link')))
    joints, links = set(), ['shell_link']
    for name, child in child_of.get('base_link', []):
        # the caster too: as a 10 g body of its own it sinks into the floor under 5 kg
        if child.endswith('_weight_block') or child == 'front_caster_link':
            joints.add(name)
    while links:
        for name, child in child_of.get(links.pop(), []):
            joints.add(name)
            links.append(child)
    for block in root.iter('gazebo'):
        if block.get('reference') in joints:
            for tag in ('preserveFixedJoint', 'disableFixedJointLumping'):
                for item in block.findall(tag):
                    block.remove(item)


def _own_colours(root):
    for block in root.iter('gazebo'):
        for visual in block.findall('visual'):
            material = visual.find('material')
            if material is None or material.find('ambient') is not None:
                continue
            if block.get('reference').endswith('_weight_block'):     # light grey in the mesh
                ET.SubElement(material, 'ambient').text = material.findtext('diffuse')
            else:
                visual.remove(material)


def _steady_masses(root):
    """Masses Classic can solve. The total weight stays within 10 %."""
    for link in root.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        name, inertia = link.get('name'), inertial.find('inertia')
        if name == 'base_link':
            # centre of mass clearly between wheels and caster, or the robot see-saws
            inertial.find('origin').set('xyz', '0.04 0 0.05')
        elif name.startswith('wheel_drop_'):
            inertial.find('mass').set('value', '0.3')
            for key in ('ixx', 'iyy', 'izz'):
                inertia.set(key, '0.0002')
        for key in ('ixx', 'iyy', 'izz'):
            inertia.set(key, str(max(float(inertia.get(key)), 1e-5)))


def _lidar(sensor, rate, samples):
    sensor.find('update_rate').text = str(float(rate))
    sensor.find('visualize').text = 'false'
    sensor.find('ray/scan/horizontal/samples').text = str(int(samples))
    for plugin in sensor.findall('plugin'):
        sensor.remove(plugin)
    plugin = ET.SubElement(sensor, 'plugin', name='rplidar_scan',
                           filename='libgazebo_ros_ray_sensor.so')
    ros = ET.SubElement(plugin, 'ros')
    ET.SubElement(ros, 'remapping').text = '~/out:=scan'
    ET.SubElement(plugin, 'output_type').text = 'sensor_msgs/LaserScan'
    ET.SubElement(plugin, 'frame_name').text = 'rplidar_link'
