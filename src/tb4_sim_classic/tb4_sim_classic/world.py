"""Gazebo Classic world from a 2D map: walls, boxes the map does not know, station signs
and virtual people.

    ros2 run tb4_sim_classic world_from_map maps/nha.yaml --stations maps/nha_tram.yaml \
        --out ~/maps/sim/nha.world

World x/y = map x/y, so the map and the station file are valid in Gazebo as they are.
The map reading and the wall merging come from robot_bringup.map_to_world.
"""

import argparse
import math
import os
import sys

import yaml

from robot_bringup import map_to_world, sim_scenario
from tb4_sim_classic import customers, house, people as figures

COLOURS = {'S': '0.2 0.7 0.3', 'A': '0.9 0.3 0.2', 'B': '0.2 0.4 0.9', 'C': '0.9 0.7 0.1',
           'D': '0.6 0.3 0.8'}
SHIRTS = ('0.85 0.45 0.2', '0.2 0.5 0.8', '0.7 0.2 0.4', '0.3 0.6 0.3')
CUSTOMER_SHIRTS = ('0.85 0.15 0.15', '0.95 0.7 0.1')


def _material(rgb):
    return (f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>')


def _cylinder(radius, length):
    return (f'<geometry><cylinder><radius>{radius}</radius><length>{length}</length>'
            '</cylinder></geometry>')


def pose_names(person, block=False):
    """The figures a person of the scenario needs (block: they get in the robot's way)."""
    if block and person.walking:
        return ['dien_thoai', 'dung'] + [f'di_{i}' for i in range(figures.FRAMES)]
    return [f'di_{i}' for i in range(figures.FRAMES)] if person.walking else ['dung']


def _figure(files, first, phone=None):
    """One link per pose (sim_actors shows one and keeps the others under the floor)."""
    out = []
    for name, path in files.items():
        extra, z = '', 0 if name == first else customers.HIDDEN_Z
        if name == 'dien_thoai' and phone is not None:
            extra = (f'<visual name="p"><pose>{phone[0] + 0.03:.3f} {phone[1]:.3f} {phone[2]:.3f} '
                     '0 -0.6 0</pose><geometry><box><size>0.012 0.075 0.15</size></box></geometry>'
                     f'{_material("0.05 0.05 0.06")}</visual>')
        out.append(
            f'<link name="{name}"><pose>0 0 {z} 0 0 0</pose>'
            '<kinematic>true</kinematic><gravity>false</gravity><visual name="v"><geometry><mesh>'
            f'<uri>file://{path}</uri></mesh></geometry></visual>{extra}</link>')
    return ''.join(out)


def person_sdf(person, index=0, files=None, phone=None):
    """A person the lidar can see. No contact force: walking into the robot must not push
    it, the test is whether the robot keeps its distance.

    files: {pose name: mesh}; without them (Gazebo's figures not found) a plain cylinder man."""
    x, y, yaw = person.at(0.0)[:3]
    ghost = ('<surface><contact><collide_without_contact>true</collide_without_contact>'
             '</contact></surface>')
    shirt = SHIRTS[index % len(SHIRTS)]
    body = (
        f'<model name="{person.name}"><static>false</static>'
        f'<pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>'
        '<link name="body"><kinematic>true</kinematic><gravity>false</gravity>'
        f'<collision name="c"><pose>0 0 0.85 0 0 0</pose>{_cylinder(0.2, 1.7)}{ghost}</collision>')
    if files:
        return body + '</link>' + _figure(files, next(iter(files)), phone) + '</model>'
    return body + (
        f'<visual name="legs"><pose>0 0 0.42 0 0 0</pose>{_cylinder(0.14, 0.84)}'
        f'{_material("0.2 0.2 0.3")}</visual>'
        f'<visual name="torso"><pose>0 0 1.14 0 0 0</pose>{_cylinder(0.2, 0.6)}'
        f'{_material(shirt)}</visual>'
        '<visual name="head"><pose>0 0 1.57 0 0 0</pose><geometry><sphere><radius>0.13</radius>'
        f'</sphere></geometry>{_material("0.9 0.75 0.6")}</visual>'
        '<visual name="nose"><pose>0.14 0 1.57 0 0 0</pose><geometry><sphere><radius>0.03'
        f'</radius></sphere></geometry>{_material("0.8 0.5 0.4")}</visual></link></model>')


def load_boxes(path):
    """[(name, x, y, yaw, size_x, size_y, height)] from  boxes: [{x, y, size: 0.5}]."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    out = []
    for i, item in enumerate(data.get('boxes') or []):
        size = item.get('size', 0.4)
        sx, sy = size if isinstance(size, (list, tuple)) else (size, size)
        out.append((str(item.get('name', f'thung_{i + 1}')), float(item['x']), float(item['y']),
                    float(item.get('yaw', 0.0)), float(sx), float(sy),
                    float(item.get('height', 0.5))))
    return out


def box_sdf(box):
    name, x, y, yaw, sx, sy, h = box
    geometry = f'<geometry><box><size>{sx} {sy} {h}</size></box></geometry>'
    return (f'<model name="{name}"><static>true</static>'
            f'<pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 {yaw:.4f}</pose><link name="l">'
            f'<collision name="c">{geometry}</collision>'
            f'<visual name="v">{geometry}{_material("0.65 0.45 0.25")}</visual></link></model>')


def station_sdf(sid, x, y):
    """A coloured disc on the floor: seen in Gazebo, no collision."""
    return (f'<model name="tram_{sid}"><static>true</static><pose>{x:.3f} {y:.3f} 0.002 0 0 0'
            f'</pose><link name="l"><visual name="v">{_cylinder(0.3, 0.004)}'
            f'{_material(COLOURS.get(sid, "0.5 0.5 0.5"))}</visual></link></model>')


def _box(name, x, y, z, yaw, size, rgb, solid):
    """solid: seen by the lidar and in the way; else a thing sim_actors moves about."""
    geometry = '<geometry><box><size>{} {} {}</size></box></geometry>'.format(*size)
    kind = (f'<collision name="c">{geometry}</collision>' if solid
            else '<kinematic>true</kinematic><gravity>false</gravity>')
    tape = '' if solid else (
        '<visual name="t"><geometry><box><size>{} {} {}</size></box></geometry>'.format(
            size[0] + 0.002, 0.05, size[2] + 0.002) + f'{_material("0.85 0.75 0.55")}</visual>')
    return (f'<model name="{name}"><static>{str(solid).lower()}</static>'
            f'<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose><link name="l">{kind}'
            f'<visual name="v">{geometry}{_material(rgb)}</visual>{tape}</link></model>')


def customer_sdf(spots, stations, drawn):
    """The people waiting at the stations, each with a stool and a parcel."""
    out, at = [], {sid: (x, y) for sid, x, y in stations}
    for i, (sid, (wait, stool)) in enumerate(spots.items()):
        shirt = i % len(CUSTOMER_SHIRTS)
        files = drawn.files(f'khach_{shirt}', CUSTOMER_SHIRTS[shirt],
                            ['dien_thoai'] + [n for n in figures.POSES if n != 'dien_thoai'])
        yaw = math.atan2(at[sid][1] - wait[1], at[sid][0] - wait[0])
        person = sim_scenario.Person(f'khach_{sid}', [wait], yaw=yaw)
        out.append(person_sdf(person, files=files, phone=drawn.poses['dien_thoai'].hands))
        turn = math.atan2(stool[1] - wait[1], stool[0] - wait[0])
        out.append(_box(f'ghe_{sid}', *stool, customers.STOOL_H / 2, turn,
                        (0.3, 0.3, customers.STOOL_H), '0.45 0.3 0.2', True))
        out.append(_box(f'hang_{sid}', *stool, customers.STOOL_H + customers.PARCEL[2] / 2, turn,
                        customers.PARCEL, '0.72 0.5 0.28', False))
    return out


def world_sdf(name, walls, extra, floor=True, speed=1.0):
    """floor: draw the grey floor (a 3D house brings its own). speed: 1 = as fast as real time."""
    drawn = ('<visual name="v"><cast_shadows>false</cast_shadows><geometry><plane>'
             '<normal>0 0 1</normal><size>100 100</size></plane></geometry>'
             f'{_material("0.5 0.5 0.47")}</visual>' if floor else '')
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="{name}">
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>1.0</update_rate>
    </plugin>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>{speed}</real_time_factor>
      <real_time_update_rate>{1000 * speed:.0f}</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <gui><camera name="user_camera"><pose>-1 -11 11 0 0.85 1.57</pose></camera></gui>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.75 0.8 0.85 1</background>
      <shadows>false</shadows></scene>
    <light name="sun" type="directional"><cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular><direction>-0.4 0.2 -0.9</direction></light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane>
        </geometry></collision>
      {drawn}
    </link></model>
    {walls}
    {extra}
  </world>
</sdf>
"""


def customers_file(world_path):
    return os.path.splitext(world_path)[0] + '_khach.yaml'


def build(map_yaml, stations_file, out, people=None, boxes=(), extra_models=(),
          house_yaml=None, with_customers=False, speed=1.0, block=False):
    """Write the world and its people scenario; -> (world path, people path, wall count).

    house_yaml: show this 3D house instead of the grey walls (house.py).
    with_customers: someone at each station to load and unload (customers.py); needs Gazebo's
    figures, their file is customers_file(out).
    block: whoever walks waits instead, to get in the robot's way (blocker.py)."""
    rows, res, ox, oy = map_to_world.read_map(map_yaml)
    rects = map_to_world.rectangles(rows)
    walls = map_to_world.walls_sdf(rects, res, ox, oy, len(rows))
    pieces = house.models(house_yaml) if house_yaml else []
    if pieces:
        walls = house.without_looks(walls)
    stations = map_to_world.stations_from(stations_file)
    if people is None:
        people = sim_scenario.auto_scenario(stations)
    extra = ([station_sdf(*s) for s in stations] + [box_sdf(b) for b in boxes]
             + list(extra_models) + pieces)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    drawn = None
    if figures.media_folder() and (people or with_customers):
        drawn = figures.Figures(os.path.join(os.path.dirname(os.path.abspath(out)), 'nguoi'))
    for i, p in enumerate(people):
        extra.append(person_sdf(p, i, drawn and drawn.files(
            f'nguoi_{i % len(SHIRTS)}', SHIRTS[i % len(SHIRTS)], pose_names(p, block)),
            drawn and drawn.poses['dien_thoai'].hands))
    spots = {}
    if with_customers and drawn:
        paths = [p.at(p.period * k / 40)[:2] for p in people for k in range(40)]
        spots = customers.places(rows, res, ox, oy, stations, boxes, paths)
        extra += customer_sdf(spots, stations, drawn)
    if drawn:
        customers.save(customers_file(out), spots, stations, drawn)
    elif os.path.exists(customers_file(out)):
        os.remove(customers_file(out))
    name = os.path.splitext(os.path.basename(out))[0]
    with open(out, 'w', encoding='utf-8') as f:
        f.write(world_sdf(name, walls, '\n    '.join(extra), floor=not pieces, speed=speed))
    people_out = os.path.splitext(out)[0] + '_people.yaml'
    with open(people_out, 'w', encoding='utf-8') as f:
        f.write(sim_scenario.dump(people))
    return out, people_out, len(rects)


def dock_pose(x, y, yaw, ahead=0.147):
    """The dock in front of a docked robot, facing it.

    The simulator counts the robot as docked up to 0.168 m, and docking ends up to 1 cm short
    of where the robot started; closer than 0.146 m the bumper touches the dock."""
    return x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw + math.pi


def main(argv=None):
    ap = argparse.ArgumentParser(description='World Gazebo Classic từ map 2D')
    ap.add_argument('map_yaml')
    ap.add_argument('--stations', required=True, help='file trạm, có S')
    ap.add_argument('--out', required=True, help='file .world')
    ap.add_argument('--people', help='kịch bản người .yaml (mặc định: tự đặt theo trạm)')
    ap.add_argument('--no-people', action='store_true')
    ap.add_argument('--boxes', help='file thùng lạ .yaml')
    args = ap.parse_args(argv)
    exp = os.path.expanduser
    people = [] if args.no_people else \
        sim_scenario.load(exp(args.people)) if args.people else None
    boxes = load_boxes(exp(args.boxes)) if args.boxes else ()
    out, people_out, walls = build(exp(args.map_yaml), exp(args.stations), exp(args.out),
                                   people, boxes)
    print(f'{out}: {walls} khối tường, {len(boxes)} thùng; người: {people_out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
