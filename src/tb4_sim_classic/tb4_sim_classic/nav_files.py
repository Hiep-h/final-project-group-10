"""The files AMCL and Nav2 get in the simulation (no ROS node here).

AMCL: with the files of the real robot it sat 10-17 cm off. Two causes:
- cleaned maps have furniture filled in solid black. A laser point that sinks into a solid
  block costs AMCL nothing, so the pose is pulled into the furniture. hollow_map() writes a
  copy where only the outline is black and the inside is unknown, as in a scanned map;
- the noise AMCL expects is that of real wheels on a real floor. sim_amcl() lowers it.

Nav2: in Humble a StaticLayer reads use_maximum and trinary_costmap from the costmap node, not
from its own section. Without the first the proxemics layer (a second StaticLayer) replaces the
map: every wall the lidar does not see right now is gone from the costmap and Nav2 plans through
it. Without the second only the lethal core of the layer arrives and the graded costs around it
are dropped, so the robot passes people as if the layer were off.
graded_layers() sets both where they are read.
DWB alone dithers for up to half a minute when the way starts behind the robot, "Failed to make
progress". turn_first() puts Nav2's rotation shim before it: turn on the spot, then drive.

Stations: S faces away from the dock (that is how the robot stands after undocking). The real
Create 3 finds the dock from there, the simulated one only sees it in front of itself.
stations_facing_dock() turns S around for the way home.

None of the files given by the user is changed.
"""

import math
import os

import numpy as np
import yaml
from PIL import Image

UNKNOWN = 205           # what map_saver writes for unknown cells

SIM_AMCL = {'alpha1': 0.05, 'alpha2': 0.05, 'alpha3': 0.05, 'alpha4': 0.05, 'alpha5': 0.05,
            'update_min_d': 0.1}
SHIM = {'plugin': 'nav2_rotation_shim_controller::RotationShimController',
        'angular_dist_threshold': 0.785, 'forward_sampling_distance': 0.5,
        'rotate_to_heading_angular_vel': 0.9, 'max_angular_accel': 3.2,
        'simulate_ahead_time': 1.0, 'rotate_to_goal_heading': True}


def hollow_map(map_yaml, out_yaml):
    """Write the copy (yaml + pgm next to it); -> number of cells emptied."""
    with open(map_yaml, encoding='utf-8') as f:
        info = yaml.safe_load(f)
    image = np.array(Image.open(os.path.join(os.path.dirname(os.path.abspath(map_yaml)),
                                             info['image'])).convert('L'))
    dark = image / 255.0 if info.get('negate') else (255 - image) / 255.0
    solid = np.pad(dark > float(info.get('occupied_thresh', 0.65)), 1, constant_values=True)
    rows, cols = image.shape
    inside = np.logical_and.reduce([solid[1 + i:rows + 1 + i, 1 + j:cols + 1 + j]
                                    for i in (-1, 0, 1) for j in (-1, 0, 1)])
    image[inside] = 255 - UNKNOWN if info.get('negate') else UNKNOWN
    out_pgm = os.path.splitext(out_yaml)[0] + '.pgm'
    os.makedirs(os.path.dirname(os.path.abspath(out_yaml)), exist_ok=True)
    Image.fromarray(image).save(out_pgm)
    with open(out_yaml, 'w', encoding='utf-8') as f:
        yaml.safe_dump({**info, 'image': os.path.basename(out_pgm)}, f, sort_keys=False)
    return int(inside.sum())


def sim_amcl(source, out):
    """`source`: a localization.yaml already tuned by robot_bringup.nav_params."""
    with open(source, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    data['amcl']['ros__parameters'].update(SIM_AMCL)
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out


def graded_layers(source, out):
    """`source`: TurtleBot 4's nav2.yaml; the copy is what robot_bringup starts from."""
    with open(source, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    for costmap in ('local_costmap', 'global_costmap'):
        data[costmap][costmap]['ros__parameters'].update(use_maximum=True, trinary_costmap=False)
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out


def turn_first(source, out):
    with open(source, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    follow = data['controller_server']['ros__parameters']['FollowPath']
    follow.update({'primary_controller': follow['plugin'], **SHIM})
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out


def stations_facing_dock(source, out):
    with open(source, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    for item in data['destinations']:
        if str(item['id']).upper() == 'S':
            yaw = float(item['pose'].get('yaw', 0.0)) + math.pi
            item['pose']['yaw'] = round(math.atan2(math.sin(yaw), math.cos(yaw)), 4)
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return out
