"""The people who order and receive (no ROS here): one waits near each station, beside a stool
with a parcel on it.

The sender orders on the phone, takes the parcel from the stool, puts it on the robot when it has
arrived and steps back; the receiver takes it off the robot. They follow /delivery/status only:
the buttons on the web page are still pressed by whoever uses the page."""
from __future__ import annotations

import itertools
import math
from collections import deque

import numpy as np
import yaml

from tb4_sim_classic.people import BENDS, FRAMES

PARCEL = (0.26, 0.20, 0.18)          # length, width, height
STOOL_H = 0.35                       # as high as the robot's top plate, so one bend does for both
ROBOT_TOP = 0.356
WAIT_M = (1.4, 1.7, 2.0, 2.3)        # from the station: outside the robot's 0.8 m stop distance
CLEAR_M = 1.1                        # from the robot's way, if there is room
SPEED = 0.7                          # m/s
TURN = math.radians(200)             # rad/s
HIDDEN_Z = -10.0                     # things not shown wait under the floor
BEND_S = 0.9                         # down, and again up


# --- where they stand ---------------------------------------------------------------------

def _routes(solid, starts):
    """Shortest paths over free cells from the first cell of `starts` to the others."""
    (goal, *others), (h, w) = starts, solid.shape
    came, todo = {goal: None}, deque([goal])
    while todo:
        r, c = todo.popleft()
        for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1),
                  (r + 1, c + 1), (r + 1, c - 1), (r - 1, c + 1), (r - 1, c - 1)):
            if 0 <= n[0] < h and 0 <= n[1] < w and n not in came and not solid[n]:
                came[n] = (r, c)
                todo.append(n)
    out = []
    for cell in others:
        way = []
        while cell in came and cell is not None:
            way.append(cell)
            cell = came[cell]
        out += _straight(solid, way)
    return out


def _straight(solid, way):
    """The same way without the corners of the grid: straight on for as long as it is free."""
    def line(a, b):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
        return [(round(a[0] + (b[0] - a[0]) * i / n), round(a[1] + (b[1] - a[1]) * i / n))
                for i in range(n + 1)]

    out, i = way[:1], 0
    while i < len(way) - 1:
        j = next((j for j in range(len(way) - 1, i + 1, -1)
                  if not any(solid[c] for c in line(way[i], way[j]))), i + 1)
        out += line(way[i], way[j])
        i = j
    return out


def places(rows, res, ox, oy, stations, boxes=(), avoid=()):
    """{station id: ((x, y) to wait at, (x, y) of the stool)}: clear of the walls and out of the
    robot's way. A station without room gets nobody.

    rows..oy: map_to_world.read_map; boxes: world.load_boxes; avoid: points others walk over."""
    rows = np.array(rows, dtype=bool)
    r, c = np.nonzero(rows)
    walls = np.c_[ox + (c + 0.5) * res, oy + (len(rows) - r - 0.5) * res]
    for _, x, y, _, sx, sy, _ in boxes:
        walls = np.r_[walls, [[x + i * sx / 2, y + j * sy / 2]
                              for i in (-1, 0, 1) for j in (-1, 0, 1)]]

    def gap(points, others):
        points, others = np.atleast_2d(points), np.atleast_2d(others)
        near = others[np.abs(others - points.mean(axis=0)).max(axis=1) < 4.0]
        if not len(near):
            return 4.0
        return float(np.hypot(*(points[:, None] - near[None]).transpose(2, 0, 1)).min())

    # the map in cells of 0.1 m, walls made thicker by about the robot's radius
    step = 0.1
    x0, y0 = walls.min(axis=0) - 0.5
    shape = np.ceil((walls.max(axis=0) + 0.5 - (x0, y0)) / step).astype(int)[::-1]
    solid = np.zeros(shape, dtype=bool)
    cells = ((walls - (x0, y0)) / step).astype(int)
    for i in range(-2, 3):
        for j in range(-2, 3):
            solid[np.clip(cells[:, 1] + i, 0, shape[0] - 1),
                  np.clip(cells[:, 0] + j, 0, shape[1] - 1)] = True

    def cell(x, y):
        return int((y - y0) / step), int((x - x0) / step)

    out = {}
    for sid, x, y in stations:
        if sid == 'S':
            continue
        here = np.array([x, y])
        ways = _routes(solid, [cell(x, y)] + [cell(*s[1:]) for s in stations if s[0] != sid])
        way = np.array([[x0 + (c + 0.5) * step, y0 + (r + 0.5) * step] for r, c in ways]
                       + [list(p) for p in avoid] or [[1e3, 1e3]])
        best = None
        for far, a in itertools.product(WAIT_M, np.radians(np.arange(0, 360, 15))):
            spot = here + far * np.array([math.cos(a), math.sin(a)])
            path = here + np.linspace(0.35, far, 16)[:, None] / far * (spot - here)
            if gap(spot, walls) < 0.35 or gap(path, walls) < 0.25 or gap(spot, way) < 0.5:
                continue
            for b in np.radians(np.arange(0, 360, 30)):
                stool = spot + 0.48 * np.array([math.cos(b), math.sin(b)])
                if gap(stool, walls) < 0.2 or gap(stool, way) < 0.55 \
                        or np.hypot(*(stool - here)) < WAIT_M[0]:
                    continue
                # far enough from the robot's way that it does not stop for them, else it waits
                # there for good: they stay where they are
                score = 3 * min(gap(spot, way), CLEAR_M) + min(gap(stool, way), 1.0) \
                    + 0.5 * min(gap(spot, walls), 0.8) - 0.5 * far
                if best is None or score > best[0]:
                    best = (score, spot, stool)
        if best:
            out[sid] = tuple(tuple(round(float(v), 3) for v in p) for p in best[1:])
    return out


def save(path, spots, stations, figures):
    """What sim_actors needs to know."""
    at = {sid: (x, y) for sid, x, y in stations}
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump({
            'stride': round(figures.stride, 4),
            'hands': {n: [round(float(v), 4) for v in p.hands] for n, p in figures.poses.items()},
            'customers': [{'station': sid, 'at': list(at[sid]), 'wait': list(spot),
                           'stool': list(stool)} for sid, (spot, stool) in spots.items()]}, f)


# --- what they do -------------------------------------------------------------------------

def _turn_towards(yaw, goal, most):
    d = (goal - yaw + math.pi) % (2 * math.pi) - math.pi
    return goal if abs(d) <= most else yaw + math.copysign(most, d)


class Customer:
    """One person: step(dt) moves them, order(...) tells them how the delivery stands."""

    def __init__(self, station, at, wait, stool, hands, stride):
        self.station, self.name = station, f'khach_{station}'
        self.at, self.wait, self.stool = at, wait, stool
        self._hands, self._stride = hands, stride
        self.x, self.y = wait
        self.yaw = self._facing(at)
        self.vx = self.vy = 0.0
        self.pose = 'dien_thoai'
        self.parcel = 'stool'                 # stool, hand, robot, gone
        self.handed_over = None               # delivery id last put on / taken off the robot
        self._todo, self._walked, self._bent = deque(), 0.0, 0.0
        self._sending = self._served = None

    def _facing(self, point):
        return math.atan2(point[1] - self.y, point[0] - self.x)

    def order(self, delivery_id, source, destination, state, robot):
        """robot: its (x, y) in the world, or None."""
        if self.station == source and self._sending != delivery_id \
                and state in ('PENDING', 'TO_PICKUP', 'WAIT_LOADING'):
            self._sending = delivery_id
            self.parcel = 'stool'
            self._todo.extend([('turn', self.stool), ('reach', self.stool), ('bend', 1),
                               ('parcel', 'hand'), ('bend', 0), ('walk', self.wait),
                               ('turn', self.at)])
        if self.station == destination and self.parcel == 'stool' and state == 'TO_PICKUP':
            self.parcel = 'gone'              # they wait for one, so there is none beside them
        role = {(source, 'WAIT_LOADING'): 'load', (destination, 'WAIT_UNLOADING'): 'unload'}.get(
            (self.station, state))
        if role and robot and self._served != (delivery_id, role):
            self._served = (delivery_id, role)
            self._todo.extend([('turn', robot), ('reach', robot), ('bend', 1),
                               ('parcel', 'robot' if role == 'load' else 'hand'),
                               ('done', delivery_id), ('bend', 0), ('wait', 0.3),
                               ('turn', self.wait), ('walk', self.wait), ('turn', self.at)])

    @property
    def busy(self):
        return bool(self._todo)

    def step(self, dt):
        self.vx = self.vy = 0.0
        left = dt
        while self._todo and left > 0:
            what, value = self._todo[0]
            left = getattr(self, '_' + what)(value, left)
            if left is not None:
                self._todo.popleft()
            else:
                break
        self._choose_pose()

    # each: does up to dt seconds of it; -> seconds left when finished, None when not
    def _turn(self, point, dt):
        goal = self._facing(point)
        if math.dist(point, (self.x, self.y)) < 0.05:
            return dt
        self.yaw = _turn_towards(self.yaw, goal, TURN * dt)
        return 0.0 if self.yaw == goal else None

    def _walk(self, point, dt, stop=0.0):
        dx, dy = point[0] - self.x, point[1] - self.y
        far = math.hypot(dx, dy) - stop
        if abs(far) < 0.01:
            return dt
        step = math.copysign(min(SPEED * dt, abs(far)), far)
        ux, uy = dx / math.hypot(dx, dy), dy / math.hypot(dx, dy)
        if far > 0.3:
            self.yaw = _turn_towards(self.yaw, math.atan2(uy, ux), TURN * dt)
        self.x, self.y = self.x + ux * step, self.y + uy * step
        self.vx, self.vy = ux * step / dt, uy * step / dt
        self._walked += step
        return 0.0 if abs(step) >= abs(far) else None

    def _reach(self, point, dt):
        """Walk until the hands, once bent down, are over the point."""
        return self._walk(point, dt, stop=self._hands[f'cui_{BENDS}'][0])

    def _bend(self, goal, dt):
        step = dt / BEND_S
        self._bent = min(self._bent + step, 1.0) if goal else max(self._bent - step, 0.0)
        return 0.0 if self._bent == goal else None

    def _wait(self, _, dt):
        value = self._todo[0][1] - dt
        self._todo[0] = ('wait', value)
        return 0.0 if value <= 0 else None

    def _parcel(self, where, dt):
        self.parcel = where
        return dt

    def _done(self, delivery_id, dt):
        self.handed_over = delivery_id
        return dt

    def _choose_pose(self):
        holding = self.parcel == 'hand'
        bend = round(self._bent * BENDS)
        if self.vx or self.vy:
            k = int(self._walked / self._stride * FRAMES) % FRAMES
            self.pose = ('om_di_' if holding else 'di_') + str(k)
        elif bend:
            self.pose = f'cui_{bend}'
        elif holding:
            self.pose = 'om'
        else:
            self.pose = 'dung' if self._todo else 'dien_thoai'

    def parcel_pose(self, robot):
        """(x, y, z, yaw) of the parcel's middle; robot: (x, y, yaw) or None."""
        half = PARCEL[2] / 2
        if self.parcel == 'hand':
            hx, hy, hz = self._hands[self.pose]
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            return self.x + c * hx - s * hy, self.y + s * hx + c * hy, hz - 0.05, self.yaw
        if self.parcel == 'robot' and robot:
            return robot[0], robot[1], ROBOT_TOP + half, robot[2]
        z = HIDDEN_Z if self.parcel == 'gone' else STOOL_H + half
        return *self.stool, z, math.atan2(self.stool[1] - self.wait[1],
                                          self.stool[0] - self.wait[0])


def step_all(customers, dt):
    """Everyone's step(dt); -> those who have just put a parcel on the robot or taken it."""
    done = []
    for customer in customers:
        before = customer.handed_over
        customer.step(dt)
        if customer.handed_over == before:
            continue
        done.append(customer)
        if customer.parcel == 'hand':
            for sender in customers:          # it was the sender's: now it is in this hand
                if sender.parcel == 'robot':
                    sender.parcel = 'gone'
    return done
