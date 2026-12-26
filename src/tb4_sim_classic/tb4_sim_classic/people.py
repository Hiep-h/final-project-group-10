"""People that look like people: poses of the walking and the standing figure that come with
Gazebo Classic, written as plain meshes.

Gazebo's own animated actors cannot be used as they are: the lidar does not see them and they
follow a fixed timetable, while ours turn back in front of the robot. So a walking person is one
invisible solid cylinder plus FRAMES still figures, of which sim_actors shows the one that fits
the distance walked."""
from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from collections import namedtuple

import numpy as np

FRAMES = 24              # still figures in one round of two steps
BENDS = 4                # and from upright to bent down
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
# files: pose name -> mesh; the poses (dung, dien_thoai, om, cui_1.., di_0.., om_di_0..) are listed
# in POSES
Pose = namedtuple('Pose', 'points hands')
POSES = (['dung', 'dien_thoai', 'om'] + [f'cui_{i}' for i in range(1, BENDS + 1)]
         + [f'di_{i}' for i in range(FRAMES)] + [f'om_di_{i}' for i in range(FRAMES)])
HAIR, SHOES = '0.09 0.06 0.05', '0.08 0.08 0.09'


def media_folder():
    """Where Gazebo keeps walk.dae, or None."""
    paths = os.environ.get('GAZEBO_RESOURCE_PATH', '').split(os.pathsep)
    for p in [p for p in paths if p] + ['/usr/share/gazebo-11']:
        folder = os.path.join(p, 'media', 'models')
        if all(os.path.isfile(os.path.join(folder, f)) for f in ('walk.dae', 'stand.dae')):
            return folder
    return None


def _numbers(node):
    return np.array(node.text.split(), dtype=float)


class Figure:
    """A skinned COLLADA figure: vertices(k) is its shape at key frame k."""

    def __init__(self, path):
        self.walks = os.path.basename(path) == 'walk.dae'
        root = ET.parse(path).getroot()
        self._by_id = {n.get('id'): n for n in root.iter() if n.get('id')}
        mesh = root.find('.//c:geometry/c:mesh', NS)
        self._points = self._source(mesh.find("c:vertices/c:input[@semantic='POSITION']", NS))
        self._points = np.c_[self._points.reshape(-1, 3), np.ones(len(self._points) // 3)]
        self.faces = {p.get('material'): self._triangles(p)
                      for p in mesh.findall('c:polylist', NS)}
        self.colours = {}
        for name in self.faces:
            colour = self._by_id[name + '-effect'].find('.//c:diffuse/c:color', NS)
            self.colours[name] = _numbers(colour)[:3]
        self._skin(root.find('.//c:controller/c:skin', NS))
        self._joints(root)
        self._dress()
        self._lighten('skin-mat', 'shoes', 'hair')

    def _source(self, node):
        """The numbers (or names) an <input> or <sampler> input points to."""
        array = self._by_id[node.get('source')[1:]]
        array = next(a for a in array if a.tag.endswith('_array'))
        return array.text.split() if 'Name' in array.tag or 'IDREF' in array.tag \
            else _numbers(array)

    def _triangles(self, poly):
        inputs = {i.get('semantic'): int(i.get('offset')) for i in poly.findall('c:input', NS)}
        width = max(inputs.values()) + 1
        corners = _numbers(poly.find('c:p', NS)).astype(int).reshape(-1, width)
        corners, out, at = corners[:, inputs['VERTEX']], [], 0
        for n in _numbers(poly.find('c:vcount', NS)).astype(int):
            out += [(corners[at], corners[at + i], corners[at + i + 1]) for i in range(1, n - 1)]
            at += n
        return np.array(out)

    def _skin(self, skin):
        self._bind = _numbers(skin.find('c:bind_shape_matrix', NS)).reshape(4, 4)
        inputs = {i.get('semantic'): i for i in skin.findall('c:joints/c:input', NS)}
        self._names = self._source(inputs['JOINT'])
        self._inverse = self._source(inputs['INV_BIND_MATRIX']).reshape(-1, 4, 4)
        table = skin.find('c:vertex_weights', NS)
        inputs = {i.get('semantic'): i for i in table.findall('c:input', NS)}
        values = self._source(inputs['WEIGHT'])
        pairs = _numbers(table.find('c:v', NS)).astype(int).reshape(-1, len(inputs))
        owner = np.repeat(np.arange(len(self._points)),
                          _numbers(table.find('c:vcount', NS)).astype(int))
        self._weights = np.zeros((len(self._points), len(self._names)))
        np.add.at(self._weights, (owner, pairs[:, int(inputs['JOINT'].get('offset'))]),
                  values[pairs[:, int(inputs['WEIGHT'].get('offset'))]])

    def _dress(self):
        """Hair and shoes, which the bare figure lacks: the skin of the feet and of the skull."""
        points = (self._points @ self._bind.T)[:, :3]
        parts = {n: self._weights[:, self._names.index(n)] for n in self._names}
        foot = sum(parts[s + b] for s in ('Left', 'Right') for b in ('Foot', 'ToeBase')) > 0.5
        head = parts['Head'] > 0.5
        low, high = points[head].min(axis=0), points[head].max(axis=0)
        front = self.pose(0)
        hips = front['Hips'] @ self._inverse[self._names.index('Hips')]
        ahead = _ahead(front) @ hips[:2, :2]
        along = points[:, :2] @ ahead
        back = (along - along[head].min()) / np.ptp(along[head])         # 0 nape .. 1 nose
        up = (points[:, 2] - low[2]) / (high[2] - low[2])
        hair = head & (up > 0.42 + 0.42 * np.clip((back - 0.4) / 0.45, 0, 1))
        skin = self.faces['skin-mat']
        shod, hairy = foot[skin].all(axis=1), hair[skin].all(axis=1)
        self.faces.update({'skin-mat': skin[~shod & ~hairy], 'shoes': skin[shod],
                           'hair': skin[hairy]})
        self.colours.update(shoes=[float(v) for v in SHOES.split()],
                            hair=[float(v) for v in HAIR.split()])

    def _lighten(self, *names, cell=0.011):
        """Merge the points of the very finely drawn skin that lie closer than `cell`."""
        cells = np.round(self._points[:, :3] / cell).astype(int)
        for name in names:
            used = np.unique(self.faces[name])
            _, first, group = np.unique(cells[used], axis=0, return_index=True,
                                        return_inverse=True)
            to = np.arange(len(self._points))
            to[used] = used[first][group.ravel()]
            faces = to[self.faces[name]]
            a, b, c = faces.T
            self.faces[name] = faces[(a != b) & (b != c) & (a != c)]

    def _joints(self, root):
        self._moves = {}
        for animation in root.iter('{%s}animation' % NS['c']):
            channel = animation.find('c:channel', NS)
            if channel is None:
                continue
            sampler = self._by_id[channel.get('source')[1:]]
            output = self._source(sampler.find("c:input[@semantic='OUTPUT']", NS))
            self._moves[channel.get('target').split('/')[0]] = output.reshape(-1, 4, 4)
        self.frames = min(len(m) for m in self._moves.values())
        self._tree = []                        # (joint, its parent, rest matrix), parents first

        def walk(node, parent):
            matrix = node.find('c:matrix', NS)
            rest = np.eye(4) if matrix is None else _numbers(matrix).reshape(4, 4)
            self._tree.append((node.get('id'), parent, rest))
            for child in node.findall('c:node', NS):
                walk(child, node.get('id'))
        walk(next(n for n in root.iter('{%s}node' % NS['c']) if n.get('type') == 'JOINT'), None)

    def pose(self, k):
        """joint name -> matrix at key frame k. (The names of joints and of nodes are the same.)"""
        world = {}
        for node, parent, rest in self._tree:
            own = self._moves[node][k] if node in self._moves else rest
            world[node] = own if parent is None else world[parent] @ own
        return world

    def _turn(self, pose, joint, rotation):
        """Turn a joint, and all that hangs on it, about its own place."""
        moved = np.eye(4)
        moved[:3, :3] = rotation
        moved[:3, 3] = pose[joint][:3, 3] - rotation @ pose[joint][:3, 3]
        below = {joint}
        for node, parent, _ in self._tree:             # parents come first
            if node in below or parent in below:
                below.add(node)
                pose[node] = moved @ pose[node]

    def aim(self, pose, joint, end, direction):
        """Turn a joint so that the bone from it to `end` points along direction
        (ahead, left, up)."""
        ahead = _ahead(pose)
        axes = np.array([[ahead[0], -ahead[1], 0], [ahead[1], ahead[0], 0], [0, 0, 1]])
        a = pose[end][:3, 3] - pose[joint][:3, 3]
        a, b = a / np.linalg.norm(a), axes @ direction / np.linalg.norm(direction)
        v = np.cross(a, b)
        cross = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        self._turn(pose, joint, np.eye(3) + cross + cross @ cross / (1 + a @ b))

    def vertices(self, pose, hands=('Left', 'Right')):
        """-> (points, middle of the hands), standing on the floor at the origin, facing +x."""
        moves = np.array([pose[n] @ inv for n, inv in zip(self._names, self._inverse)])
        bound = self._points @ self._bind.T
        points = np.einsum('vj,jab,vb->va', self._weights, moves, bound)[:, :3]
        hands = np.mean([pose[s + 'HandIndex1'][:3, 3] for s in hands], axis=0)
        feet = np.mean([pose[s + 'Foot'][:2, 3] for s in ('Left', 'Right')], axis=0)
        ahead, floor = _ahead(pose), points[:, 2].min()
        turn = np.array([[ahead[0], -ahead[1], 0], [ahead[1], ahead[0], 0], [0, 0, 1]])
        middle = pose['Hips'][:2, 3] if self.walks else feet
        zero = np.array([*middle, floor])
        return (points - zero) @ turn, (hands - zero) @ turn


def _ahead(pose):
    way = sum(pose[s + 'ToeBase'][:2, 3] - pose[s + 'Foot'][:2, 3] for s in ('Left', 'Right'))
    return way / np.hypot(*way)


def carry(figure, pose, down=0.0):
    """Hold a parcel in front with both hands; down: 0 upright .. 1 bent over a low table."""
    def mix(up, low):
        return (1 - down) * np.array(up, float) + down * np.array(low, float)

    if down:
        for side in ('Left', 'Right'):
            figure.aim(pose, side + 'UpLeg', side + 'Leg', mix([0, 0, -1], [0.75, 0, -0.75]))
            figure.aim(pose, side + 'Leg', side + 'Foot', mix([0, 0, -1], [-0.5, 0, -0.9]))
            figure.aim(pose, side + 'Foot', side + 'ToeBase', [0.9, 0, -0.35])
        figure.aim(pose, 'LowerBack', 'Neck', mix([0, 0, 1], [1, 0, 0.35]))
    for side, left in (('Left', 1), ('Right', -1)):
        figure.aim(pose, side + 'Arm', side + 'ForeArm', mix([0.15, 0.12 * left, -1],
                                                             [0.45, 0.02 * left, -1]))
        figure.aim(pose, side + 'ForeArm', side + 'Hand', mix([1, -0.25 * left, -0.05],
                                                              [0.6, -0.12 * left, -1]))
        figure.aim(pose, side + 'Hand', side + 'HandIndex1', mix([1, -0.1 * left, -0.05],
                                                                 [0.75, 0, -1]))
    return pose


def look_at_phone(figure, pose):
    figure.aim(pose, 'RightArm', 'RightForeArm', [0.25, 0.05, -1])
    figure.aim(pose, 'RightForeArm', 'RightHand', [0.75, 0.35, 0.75])
    figure.aim(pose, 'RightHand', 'RightHandIndex1', [0.75, 0.25, 0.75])
    figure.aim(pose, 'Neck1', 'Head', [0.35, 0, 1])
    return pose


def stride(figure):
    """Metres the figure walks from its first to its last key frame: one round of two steps."""
    start, end = (figure.pose(k)['Hips'][:2, 3] for k in (0, figure.frames - 1))
    return float(np.hypot(*(end - start)))


def write_obj(path, points, faces, colours):
    """OBJ with smooth normals, and its colours in a .mtl beside it."""
    used, index = np.unique(np.concatenate([f.ravel() for f in faces.values()]),
                            return_inverse=True)
    sizes = np.cumsum([f.size for f in faces.values()])[:-1]
    faces = {n: i.reshape(-1, 3) for n, i in zip(faces, np.split(index.ravel(), sizes))}
    points = points[used]
    normals = np.zeros_like(points)
    for triangles in faces.values():
        a, b, c = (points[triangles[:, i]] for i in range(3))
        for i in range(3):
            np.add.at(normals, triangles[:, i], np.cross(b - a, c - a))
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    material = os.path.splitext(path)[0] + '.mtl'
    lines = [f'mtllib {os.path.basename(material)}']
    lines += ['v %.4f %.4f %.4f' % tuple(p) for p in points]
    lines += ['vn %.3f %.3f %.3f' % tuple(n) for n in normals]
    for name, triangles in faces.items():
        lines += [f'usemtl {name}']
        lines += ['f %d//%d %d//%d %d//%d' % tuple(np.repeat(t + 1, 2)) for t in triangles]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    with open(material, 'w', encoding='utf-8') as f:
        for name, colour in colours.items():
            rgb = '%.3f %.3f %.3f' % tuple(colour)
            f.write(f'newmtl {name}\nKa {rgb}\nKd {rgb}\nKs 0.05 0.05 0.05\nd 1\n\n')


class Figures:
    """All poses, and their meshes in the colours asked for."""

    def __init__(self, folder, media=None):
        media = media or media_folder()
        if media is None:
            raise FileNotFoundError('không thấy walk.dae / stand.dae của Gazebo')
        self.folder = folder
        os.makedirs(folder, exist_ok=True)
        walk, stand = (Figure(os.path.join(media, f)) for f in ('walk.dae', 'stand.dae'))
        self._figure, self.stride = stand, stride(walk)
        steps = [round(i * (walk.frames - 1) / FRAMES) for i in range(FRAMES)]
        shapes = [stand.vertices(stand.pose(0)),
                  stand.vertices(look_at_phone(stand, stand.pose(0)), hands=['Right'])]
        shapes += [stand.vertices(carry(stand, stand.pose(0), i / BENDS))
                   for i in range(BENDS + 1)]
        shapes += [walk.vertices(walk.pose(k)) for k in steps]
        shapes += [walk.vertices(carry(walk, walk.pose(k))) for k in steps]
        self.poses = {n: Pose(*shape) for n, shape in zip(POSES, shapes)}

    def files(self, tag, shirt, names):
        """{pose name: mesh file} for one shirt colour ('r g b')."""
        colours = dict(self._figure.colours)
        colours['sweater-green'] = [float(v) for v in shirt.split()]
        out = {}
        for name in names:
            out[name] = os.path.join(self.folder, f'{tag}_{name}.obj')
            write_obj(out[name], self.poses[name].points, self._figure.faces, colours)
        return out
