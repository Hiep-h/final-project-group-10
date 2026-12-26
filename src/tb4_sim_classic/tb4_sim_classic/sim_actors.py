"""The virtual people: walks them in Gazebo, reports them as the camera would, draws them.

Takes the place of robot_bringup's sim_people, with the same topics:
- /person_detections: people in the camera's field of view, for mission_manager and
  the proxemics layer,
- /sim/people: everyone's true position, for hri_metrics,
and also moves them in Gazebo (so the lidar hits them) and draws them in RViz. The customers at
the stations and their parcels (customers.py) are played here too, from /delivery/status;
/sim/handover tells when a parcel has been put on or taken off the robot.
One node does all of it because a walker does not follow a fixed timetable: they turn back
when the robot is right in front of them, as nobody walks through a robot that has stopped.
"""

import json
import math
import os

import rclpy
import yaml
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from robot_bringup import map_to_world, sim_scenario
from robot_bringup.sim_people import PERSON_TOPIC, TRUTH_TOPIC, detections
from std_msgs.msg import String
from tb4_sim_classic.blocker import Blocker
from tb4_sim_classic.customers import HIDDEN_Z, Customer, step_all
from tb4_sim_classic.people import FRAMES
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


# The real camera measures from itself (6 cm behind the robot's centre) to the front of the
# person (the cylinder in Gazebo: 0.2 m), detections() from centre to centre
CAMERA_M = 0.2 - 0.06


def as_camera(persons):
    return [{**p, 'distance_m': round(max(0.0, p['distance_m'] - CAMERA_M), 2)}
            for p in persons]


class Walker:
    """A person of the scenario with a clock of their own."""

    def __init__(self, person):
        self.person = person
        self._t = 0.0
        self.walked = 0.0

    def now(self):
        """(x, y, yaw, vx, vy)"""
        return self.person.at(self._t)

    def step(self, dt, robot=None, turn_back_m=0.9):
        """robot: (x, y, yaw) or None. turn_back_m is from centre to centre."""
        if not self.person.walking:
            return
        x, y, _, vx, vy = self.now()
        if robot is not None:
            dx, dy = robot[0] - x, robot[1] - y
            if math.hypot(dx, dy) < turn_back_m and dx * vx + dy * vy > 0:
                self._t = self.person.period - self._t % self.person.period   # same spot, way back
        self._t = (self._t + dt) % self.person.period
        self.walked += self.person.speed * dt


class SimActors(Node):

    def __init__(self):
        super().__init__('sim_actors')
        self.declare_parameter('people', '')
        self.declare_parameter('stations_file', '')
        self.declare_parameter('rate_hz', 20.0)
        path = os.path.expanduser(self.get_parameter('people').value)
        self.declare_parameter('fov_deg', 70.0)
        self.declare_parameter('max_range_m', 6.0)
        self.declare_parameter('turn_back_m', 0.9)
        people = sim_scenario.load(path) if path else []
        self.declare_parameter('customers', '')
        path = os.path.expanduser(self.get_parameter('customers').value)
        data = {}
        if path and os.path.isfile(path):
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
        self._stride = data.get('stride')      # None: the plain figures, with one pose
        self.declare_parameter('block', 'false')      # false, true, stay, dock
        choice = self.get_parameter('block').value
        block = choice != 'false' and self._stride is not None
        during = 'COMPLETED' if choice == 'dock' else 'TO_DROPOFF'
        self._walkers = [Blocker(p, self._stride, choice in ('stay', 'dock'), during)
                         if block and p.walking else Walker(p)
                         for p in people]
        self._blockers = [w for w in self._walkers if isinstance(w, Blocker)]
        self._customers = [Customer(c['station'], c['at'], c['wait'], c['stool'], data['hands'],
                                    self._stride) for c in data.get('customers', [])]
        self._shown = {}                       # model -> its pose now above the floor
        self._still = {}                       # model -> where it was last put
        self._true_robot = None
        self._handed = self.create_publisher(String, '/sim/handover', 10)
        self.create_subscription(Odometry, '/sim_ground_truth_pose', self._on_robot,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/delivery/status', self._on_order, 10)
        self.create_subscription(String, '/tts/say', self._on_speech, 10)
        self._last = None
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._detections = self.create_publisher(String, PERSON_TOPIC, 10)
        self._truth = self.create_publisher(String, TRUTH_TOPIC, 10)
        self._client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self._pending = {}
        self._markers = self.create_publisher(MarkerArray, '/sim/markers', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._stations = self.create_publisher(MarkerArray, '/sim/stations', latched)
        stations = os.path.expanduser(self.get_parameter('stations_file').value)
        if stations:
            self._stations.publish(self._station_markers(map_to_world.stations_from(stations)))
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self._move)
        self.create_timer(0.1, self._report)
        self.create_timer(0.1, self._draw)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot(self):
        try:
            t = self._tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return None                        # AMCL has no position yet
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def _move(self):
        now = self._now()
        dt = 0.0 if self._last is None else max(now - self._last, 0.0)
        self._last = now
        robot, turn_back = self._robot(), self.get_parameter('turn_back_m').value
        for walker in self._walkers:
            walker.step(dt, robot, turn_back)
        for customer in step_all(self._customers, dt):
            self._handed.publish(String(data=json.dumps(
                {'delivery_id': customer.handed_over, 'station': customer.station})))
        if not self._client.service_is_ready():
            return
        for walker in self._walkers:
            if walker.person.walking:
                x, y, yaw = walker.now()[:3]
                if walker in self._blockers:
                    pose, first = walker.pose, 'dien_thoai'
                else:
                    pose, first = None if self._stride is None else \
                        f'di_{int(walker.walked / self._stride * FRAMES) % FRAMES}', 'di_0'
                self._place(walker.person.name, x, y, 0.0, yaw, pose, first)
        for c in self._customers:
            self._place(c.name, c.x, c.y, 0.0, c.yaw, c.pose, 'dien_thoai')
            self._place(f'hang_{c.station}', *c.parcel_pose(self._true_robot))

    def _place(self, name, x, y, z, yaw, pose=None, first=None):
        """Put a model there and show the figure `pose` (a link; `first` is the one the world
        starts with)."""
        waiting = self._pending.get(name)
        if waiting is not None and not waiting.done():
            return                             # Gazebo is slower than us: skip, do not queue
        shown = self._shown.get(name, first)
        if self._still.get(name) == (x, y, z, yaw) and shown == pose:
            return
        if self._still.get(name) != (x, y, z, yaw):
            self._still[name] = (x, y, z, yaw)
            self._set(name, name, x, y, z, yaw)
        if shown != pose:
            self._set(name, f'{name}::{pose}', x, y, z, yaw)
            self._set(name, f'{name}::{shown}', x, y, HIDDEN_Z, yaw)
            self._shown[name] = pose

    def _set(self, name, entity, x, y, z, yaw):
        state = EntityState(name=entity, reference_frame='world')
        state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, z
        state.pose.orientation.z = math.sin(yaw / 2)
        state.pose.orientation.w = math.cos(yaw / 2)
        self._pending[name] = self._client.call_async(SetEntityState.Request(state=state))

    def _on_robot(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self._true_robot = (p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _on_order(self, msg):
        order = json.loads(msg.data)
        for customer in self._customers:
            customer.order(order['delivery_id'], order['source_station'],
                           order['destination_station'], order['state'],
                           self._true_robot and self._true_robot[:2])
        for blocker in self._blockers:
            blocker.order(order['delivery_id'], order['state'])

    def _on_speech(self, _):
        for blocker in self._blockers:
            blocker.hear()

    def _everyone(self):
        """[(name, x, y, yaw, vx, vy)]"""
        return ([(w.person.name, *w.now()) for w in self._walkers]
                + [(c.name, c.x, c.y, c.yaw, c.vx, c.vy) for c in self._customers])

    def _report(self):
        stamp, everyone = round(self._now(), 3), []
        names = {}
        for i, (name, x, y, yaw, vx, vy) in enumerate(self._everyone(), start=1):
            everyone.append((i, x, y, vx, vy))
            names[i] = name, round(yaw, 3)
        self._truth.publish(String(data=json.dumps({'stamp': stamp, 'people': [
            {'id': i, 'name': names[i][0], 'yaw': names[i][1], 'x': round(x, 3),
             'y': round(y, 3), 'vx': round(vx, 3), 'vy': round(vy, 3)}
            for i, x, y, vx, vy in everyone]})))
        robot = self._robot()
        if robot is None:
            return
        self._detections.publish(String(data=json.dumps({
            'v': 1, 'stamp': stamp, 'healthy': True, 'frame_age_s': 0.0,
            'persons': as_camera(detections(everyone, robot,
                                            self.get_parameter('fov_deg').value,
                                            self.get_parameter('max_range_m').value))})))

    def _marker(self, ns, mid, kind, x, y, z, size, rgba, text=''):
        m = Marker(ns=ns, id=mid, type=kind, action=Marker.ADD, text=text)
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def _draw(self):
        out = MarkerArray()
        for i, (_, x, y, yaw, _, _) in enumerate(self._everyone()):
            out.markers.append(self._marker('nguoi', i, Marker.CYLINDER, x, y, 0.85,
                                            (0.4, 0.4, 1.7), (0.95, 0.5, 0.1, 0.8)))
            arrow = self._marker('huong', i, Marker.ARROW, x, y, 1.0, (0.6, 0.08, 0.08),
                                 (0.95, 0.5, 0.1, 1.0))
            arrow.pose.orientation.z = math.sin(yaw / 2)
            arrow.pose.orientation.w = math.cos(yaw / 2)
            out.markers.append(arrow)
        self._markers.publish(out)

    def _station_markers(self, stations):
        out = MarkerArray()
        for i, (sid, x, y) in enumerate(stations):
            out.markers.append(self._marker('tram', i, Marker.CYLINDER, x, y, 0.01,
                                            (0.6, 0.6, 0.02), (0.1, 0.6, 0.9, 0.6)))
            out.markers.append(self._marker('ten', i, Marker.TEXT_VIEW_FACING, x, y, 0.5,
                                            (0.0, 0.0, 0.5), (0.0, 0.2, 0.6, 1.0), sid))
        return out


def main(args=None):
    rclpy.init(args=args)
    node = SimActors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
