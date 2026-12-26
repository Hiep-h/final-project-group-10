"""Someone who gets in the robot's way (no ROS here), for block:=true, stay and dock.

They wait at the start of their path in the scenario, looking at the phone. When the robot comes
by with a parcel they step in front of it and stand there, still on the phone. The robot asks for
the way; at the second request they look up and walk back. With stay they never notice: the
robot has to drive round them, and they go home when it is gone. dock: the same as stay, but on
the way back to the dock, after the delivery. Once for each delivery."""
from __future__ import annotations

import math

from tb4_sim_classic.customers import _turn_towards
from tb4_sim_classic.people import FRAMES

COME_M = 1.7        # the robot is this close to where its way crosses the path: go
# They stand this far in front of the robot, centre to centre: the camera reads 0.46 m
# (sim_actors.CAMERA_M), within the stop distance (0.5 m)
AHEAD_M = 0.6
SPEED = 0.9         # m/s
TURN = math.radians(240)
REQUESTS = 2        # the robot asks this often until they notice
REACT_S = 2.5       # the sentence is spoken, then they go
PATIENCE_S = 25.0   # they go anyway
GONE_M = 2.5        # stay: the robot is this far away again: go home


class Blocker:

    def __init__(self, person, stride, stays=False, during='TO_DROPOFF'):
        """during: the state of the delivery in which they get in the way."""
        self.person, self._stride, self._stays = person, stride, stays
        self._during = during
        self.home = person.path[0]
        self.x, self.y = self.home
        self.across = person.path[-1]
        self.yaw = self._facing(self.across)
        self.vx = self.vy = 0.0
        self.pose = 'dien_thoai'
        self.doing = 'wait'                   # wait, come, stand, leave
        self._delivery = self._done = None
        self._heard, self._stood, self._walked = 0, 0.0, 0.0
        self._leave_in = None

    def now(self):
        """(x, y, yaw, vx, vy)"""
        return self.x, self.y, self.yaw, self.vx, self.vy

    @property
    def blocking(self):
        return self.doing in ('come', 'stand')

    def order(self, delivery_id, state):
        self._delivery = delivery_id if state == self._during else None

    def hear(self):
        """The robot said something."""
        if self.blocking:
            self._heard += 1
            if self._heard >= REQUESTS and self._leave_in is None:
                self._leave_in = REACT_S

    def step(self, dt, robot=None, turn_back_m=None):
        """robot: (x, y, yaw) or None. turn_back_m: for Walker only."""
        self.vx = self.vy = 0.0
        if self.doing == 'wait':
            self.yaw = _turn_towards(self.yaw, self._facing(self.across), TURN * dt)
            if robot and self._delivery not in (None, self._done) and self._near(robot):
                self.doing, self._done = 'come', self._delivery
                self._heard, self._stood, self._leave_in = 0, 0.0, None
        elif self.blocking and robot:
            self._block(dt, robot)
        elif self.doing == 'leave' and self._walk(self.home, dt):
            self.doing = 'wait'
        self._choose_pose()

    def _near(self, robot):
        """The robot comes towards the path and is almost there."""
        (x0, y0), (x1, y1) = self.home, self.across
        c, s = math.cos(robot[2]), math.sin(robot[2])
        turn = c * (y1 - y0) - s * (x1 - x0)
        if abs(turn) < 1e-6:
            return False                      # it drives along the path
        dx, dy = x0 - robot[0], y0 - robot[1]
        ahead = (dx * (y1 - y0) - dy * (x1 - x0)) / turn
        share = (dx * s - dy * c) / turn      # where on the path: 0 = home, 1 = other end
        return 0.0 < ahead < COME_M and 0.0 < share < 1.0

    def _block(self, dt, robot):
        if self.doing == 'come':
            spot = (robot[0] + AHEAD_M * math.cos(robot[2]),
                    robot[1] + AHEAD_M * math.sin(robot[2]))
            if self._walk(spot, dt):
                self.doing = 'stand'
            return
        if self._stays:
            if math.dist(robot[:2], (self.x, self.y)) > GONE_M:
                self.doing = 'leave'
            return
        self._stood += dt
        self.yaw = _turn_towards(self.yaw, self._facing(robot), TURN * dt)
        if self._leave_in is not None:
            self._leave_in -= dt
        if (self._leave_in is not None and self._leave_in <= 0) or self._stood > PATIENCE_S:
            self.doing = 'leave'

    def _facing(self, point):
        return math.atan2(point[1] - self.y, point[0] - self.x)

    def _walk(self, point, dt):
        """-> there?"""
        far = math.dist(point, (self.x, self.y))
        if far < 0.02:
            return True
        goal = self._facing(point)
        self.yaw = _turn_towards(self.yaw, goal, TURN * dt)
        if abs(math.remainder(goal - self.yaw, 2 * math.pi)) > 0.5:
            return False                      # turn round first
        step = min(SPEED * dt, far)
        self.x += step * math.cos(goal)
        self.y += step * math.sin(goal)
        if dt > 0:
            self.vx, self.vy = step / dt * math.cos(goal), step / dt * math.sin(goal)
        self._walked += step
        return step >= far

    def _choose_pose(self):
        if self.vx or self.vy:
            self.pose = f'di_{int(self._walked / self._stride * FRAMES) % FRAMES}'
        else:                                 # look up when they have noticed the robot
            self.pose = 'dung' if self._leave_in is not None and self.doing != 'wait' \
                else 'dien_thoai'
