"""The furnished 3D house a map was drawn in, shown in place of the grey blocks.

Only its looks are used. What the robot touches and the lidar sees stays the walls built from the
map: the two agree with the map exactly, and meshes make Gazebo Classic's CPU lidar slow."""
from __future__ import annotations

import math
import os
import re
import xml.etree.ElementTree as ET

import yaml


def beside(map_yaml):
    """The `<map>_3d.yaml` next to the map, or None: most maps have no 3D house."""
    path = os.path.splitext(map_yaml)[0] + '_3d.yaml'
    return path if os.path.isfile(path) else None


def on_map(pose, offset):
    """[x, y, z, roll, pitch, yaw] in the house's world -> on the map (offset: x, y, yaw)."""
    x, y, z, roll, pitch, yaw = pose
    dx, dy, turn = offset
    c, s = math.cos(turn), math.sin(turn)
    return [dx + c * x - s * y, dy + s * x + c * y, z, roll, pitch, yaw + turn]


def models(house_yaml):
    """SDF of every piece of the house, at its place on the map, without collisions."""
    with open(house_yaml, encoding='utf-8') as f:
        house = yaml.safe_load(f)
    here = os.path.dirname(os.path.realpath(house_yaml))
    world = os.path.normpath(os.path.join(here, house['world']))
    folder, out = os.path.dirname(world), []
    for item in ET.parse(world).getroot().iter('include'):
        name = item.findtext('uri').split('://')[1]
        sdf = ET.parse(os.path.join(folder, name, 'model.sdf')).getroot()
        looks = ''
        for i, visual in enumerate(sdf.iter('visual')):
            visual.set('name', f'v{i}')
            for uri in visual.iter('uri'):
                uri.text = 'file://' + os.path.join(folder, uri.text.strip().split('://')[1])
            looks += ET.tostring(visual, encoding='unicode')
        pose = on_map([float(v) for v in item.findtext('pose').split()], house['offset'])
        out.append(f'<model name="{item.findtext("name")}"><static>true</static><pose>'
                   + ' '.join(f'{v:.4f}' for v in pose)
                   + f'</pose><link name="l">{looks}</link></model>')
    return out


def without_looks(sdf):
    """The same model, invisible: it is still touched and seen by the lidar."""
    return re.sub(r'<visual .*?</visual>', '', sdf, flags=re.S)
