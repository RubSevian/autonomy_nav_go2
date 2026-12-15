"""One session-bound input for the existing FAR bridge. No velocity output."""
import json
import math
import time
import uuid

TOPICS = ('/registered_scan', '/state_estimation', '/tf', '/tf_static', '/go2/locomotion_status')


def sources(get):
    expected = (['laserMapping'], ['laserMapping'], ['laserMapping'],
                ['nav_aft_sensor', 'nav_map_camera_init', 'nav_sensor_vehicle'],
                ['go2_r3_commissioning'])
    key = []
    for topic, names in zip(TOPICS, expected):
        pubs = get(topic)
        if sorted(p.node_name for p in pubs) != names:
            return None
        key.extend(sorted(bytes(p.endpoint_gid) for p in pubs))
    return tuple(key)


class RoomRoute:
    def __init__(self, node):
        from geometry_msgs.msg import PointStamped, PoseStamped
        from std_msgs.msg import String
        self.node = node
        self.target = node.create_publisher(PointStamped, '/go2/room/far_goal', 1)
        self.heading = node.create_publisher(PoseStamped, '/go2/room/heading', 1)
        self.sub = node.create_subscription(String, '/go2/room/goal', self.receive, 1)
        self.source = self.yaw = self.error = None
        self.epoch = self.last_id = ''

    def update(self, valid, graph):
        # A recovered clock or publisher never restores an old registration.
        key = sources(graph.get) if valid else None
        if key == self.source:
            return
        self.source = key
        self.epoch = uuid.uuid4().hex if key else ''
        if self.node.gate.goal_received:
            self.node.gate.invalidate_goal()

    def status(self):
        return dict(epoch=self.epoch, accepted=self.last_id, yaw=self.yaw, error_rad=self.error)

    def validate(self, data, now):
        node = self.node
        pose = data.get('pose')
        if (not self.epoch or data.get('epoch') != self.epoch or data.get('session') != node.session
                or data.get('revision') != node.goals.revision or node.gate.goal_received
                or not isinstance(data.get('id'), str) or not 16 <= len(data['id']) <= 80
                or data['id'] == self.last_id or type(data.get('at')) not in (int,float)
                or not 0 <= now-data['at'] <= 5 or not node.goal_tf_valid
                or node.stopped_observed is None or not 0 <= now-node.stopped_observed <= node.gate.command_timeout
                or not node.gate.localization_ready(now)
                or not isinstance(pose, list) or len(pose) != 4
                or not all(type(v) in (int,float) and math.isfinite(v) and abs(v)<=1000 for v in pose)
                or abs(pose[3]) > math.pi):
            raise ValueError('Stale or invalid room goal')
        return pose

    def receive(self, message):
        from geometry_msgs.msg import PointStamped, PoseStamped
        if len(message.data) > 2048:
            return
        try:
            data = json.loads(message.data)
            x, y, z, yaw = self.validate(data, time.monotonic())
        except (ValueError, TypeError, AttributeError, OverflowError):
            return
        if not self.target.get_subscription_count() == self.heading.get_subscription_count() == 1:
            return
        node = self.node
        goal = PointStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.point.x, goal.point.y, goal.point.z = float(x), float(y), float(z)
        node.goal(goal)
        if node.goals.revision != data['revision']+1:
            return
        self.last_id, self.yaw, self.error = data['id'], yaw, None
        pose = PoseStamped()
        pose.header, pose.pose.position = goal.header, goal.point
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.heading.publish(pose)
        self.target.publish(goal)
