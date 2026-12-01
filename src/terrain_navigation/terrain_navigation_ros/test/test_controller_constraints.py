#!/usr/bin/env python3
"""Exercise controller-owned radius and configured climb angle through ROS topics."""
import math
import threading
import time
import unittest

import numpy as np
import rospy
import rostest
import tf2_geometry_msgs
import tf2_ros
from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PointStamped, TransformStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Empty
from visualization_msgs.msg import Marker


class ControllerConstraintsTest(unittest.TestCase):
    namespace = "/planner_constraints"
    radius_parameter = namespace + "/controller/fixedwing/modes/loiter/radius"

    def setUp(self):
        self.maps, self.paths, self.goals = [], [], []
        self.map_ready = threading.Event()
        self.current_position = [0.0, 0.0, 0.0]
        self.subscribers = [
            rospy.Subscriber(self.namespace + "/grid_map", GridMap, self.receive_map),
            rospy.Subscriber(self.namespace + "/planned_path", Path, self.paths.append),
            rospy.Subscriber(self.namespace + "/candidate_goal_marker", Marker, self.goals.append),
        ]
        self.origin_pub = rospy.Publisher(self.namespace + "/mavros/global_position/gp_origin",
                                          GeoPointStamped, queue_size=1, latch=True)
        self.valid_pub = rospy.Publisher(self.namespace + "/state_estimator/state_valid", Bool,
                                         queue_size=1, latch=True)
        self.odom_pub = rospy.Publisher(self.namespace + "/state_estimator/main/odom", Odometry, queue_size=1)
        self.goal_pub = rospy.Publisher(self.namespace + "/terrain_planner/goal", PointStamped, queue_size=1)
        self.plan_pub = rospy.Publisher(self.namespace + "/terrain_planner/plan", Empty, queue_size=1)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.broadcaster = tf2_ros.StaticTransformBroadcaster()
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = "world"
        transform.child_frame_id = "planner_constraints/local_origin"
        transform.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(transform)
        origin = GeoPointStamped()
        origin.position.latitude, origin.position.longitude, origin.position.altitude = 46.812305, 9.847215, 1561.23
        self.origin_pub.publish(origin)
        self.valid_pub.publish(Bool(True))
        self.timer = rospy.Timer(rospy.Duration(0.1), self.publish_odometry)

    def tearDown(self):
        self.timer.shutdown()
        for subscriber in self.subscribers:
            subscriber.unregister()

    def receive_map(self, message):
        self.maps.append(message)
        self.map_ready.set()

    def publish_odometry(self, event):
        odometry = Odometry()
        odometry.header.frame_id = "planner_constraints/terrain_map"
        # Use the latest terrain TF; the fixture does not publish a moving aircraft TF.
        odometry.header.stamp = rospy.Time(0)
        position = odometry.pose.pose.position
        position.x, position.y, position.z = self.current_position
        odometry.pose.pose.orientation.z = math.sin(math.pi / 4)
        odometry.pose.pose.orientation.w = math.cos(math.pi / 4)
        odometry.twist.twist.linear.x = 25.0
        self.odom_pub.publish(odometry)

    def wait_until(self, condition, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if condition():
                return
            time.sleep(0.05)
        self.fail(message)

    def publish_goal(self, x, y):
        goal = PointStamped()
        goal.header.frame_id = "planner_constraints/terrain_map"
        goal.point.x, goal.point.y = x, y
        self.goal_pub.publish(goal)

    def run_mission(self, start, goal, expected_radius, radius_during_search=None, expect_startup=False):
        self.current_position = start
        time.sleep(0.8)
        previous_goals, previous_paths = len(self.goals), len(self.paths)
        self.publish_goal(*goal)
        self.wait_until(lambda: len(self.goals) > previous_goals, 5, "No goal acceptance marker")
        self.assertGreater(self.goals[-1].color.g, 0.5, "Goal rejected")
        first_orbit_point = self.goals[-1].points[0]
        self.assertAlmostEqual(math.hypot(first_orbit_point.x - goal[0], first_orbit_point.y - goal[1]),
                               expected_radius, places=4)
        self.plan_pub.publish(Empty())
        if radius_during_search is not None:
            time.sleep(2.0)
            rospy.set_param(self.radius_parameter, radius_during_search)
        self.wait_until(lambda: len(self.paths) > previous_paths, 40, "No planned route")
        path = self.paths[-1]
        self.assertEqual(path.header.frame_id, "world")
        points = []
        for pose in path.poses:
            p = pose.pose.position
            point = np.array([p.x, p.y, p.z])
            if not points or np.linalg.norm(point - points[-1]) >= 0.2:
                points.append(point)
        points = np.asarray(points)
        self.assertGreater(len(points), 20)
        self.assertTrue(np.isfinite(points).all())
        delta = np.diff(points, axis=0)
        angles = np.arctan2(np.abs(delta[:, 2]), np.linalg.norm(delta[:, :2], axis=1))
        self.assertLessEqual(float(angles.max()), 0.083, "Main route ignored maximum_climb_angle=0.08")
        # Constant-radius Dubins arcs dominate the non-straight samples. Exclude
        # tiny joins and use the median to avoid discrete segment-boundary noise.
        a, b = delta[:-1, :2], delta[1:, :2]
        cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        denominator = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(a + b, axis=1)
        curvature = 2 * np.abs(cross) / np.maximum(denominator, 1e-9)
        curved = curvature > 0.002
        self.assertTrue(curved.any())
        self.assertAlmostEqual(float(np.median(1 / curvature[curved])), expected_radius, delta=2.0)
        transform = self.buffer.lookup_transform("planner_constraints/terrain_map", "world",
                                                 rospy.Time(0), rospy.Duration(2))
        end = tf2_geometry_msgs.do_transform_pose(path.poses[-1], transform).pose.position
        self.assertAlmostEqual(math.hypot(end.x - goal[0], end.y - goal[1]), expected_radius, delta=5.0)
        if expect_startup:
            self.assertGreater(points[10, 2] - points[0, 2], 0.5, "Missing startup climb")
            self.assertAlmostEqual(float(np.median(angles[:10])), 0.08, delta=0.003)
        print("Verified radius %.1f m, maximum path angle %.4f rad, startup=%s" %
              (expected_radius, angles.max(), expect_startup), flush=True)

    def test_controller_constraints(self):
        # No controller radius exists at startup, even though the planner still
        # has an obsolete minimum_turn_radius=333 parameter in this fixture.
        time.sleep(3.0)
        self.assertFalse(self.map_ready.is_set(), "Planner used a fallback radius")
        rospy.set_param(self.radius_parameter, 80.0)
        rospy.set_param(self.namespace + "/controller/fixedwing/modes/loiter/direction", 1)
        self.assertTrue(self.map_ready.wait(45), "Terrain not initialized after controller became available")
        terrain = self.maps[-1]
        elevation = np.asarray(terrain.data[terrain.layers.index("elevation")].data)
        ground = float(np.min(elevation[np.isfinite(elevation)]))
        outside_x = terrain.info.length_x / 2 + 1000
        old_safety = np.asarray(terrain.data[terrain.layers.index("minimum_safe_altitude")].data)
        # The next radius must not change an already-running RRT problem.
        self.run_mission([outside_x, 0.0, ground + 200], (outside_x, 1000), 80.0,
                         radius_during_search=120.0)
        self.assertEqual(len(self.maps), 1, "Safety layer changed during the active search")
        self.run_mission([outside_x, 0.0, ground + 20], (outside_x, 700), 120.0, expect_startup=True)
        self.assertGreater(len(self.maps), 1, "Controller radius change did not rebuild the safety layer")
        new_map = self.maps[-1]
        new_safety = np.asarray(new_map.data[new_map.layers.index("minimum_safe_altitude")].data)
        finite = np.isfinite(old_safety) & np.isfinite(new_safety)
        self.assertTrue(np.all(new_safety[finite] >= old_safety[finite] - 0.001))
        self.assertTrue(np.any(new_safety[finite] > old_safety[finite] + 1))
        # Invalid settings must block new requests rather than silently reusing a default.
        previous_paths, previous_goals = len(self.paths), len(self.goals)
        rospy.set_param(self.radius_parameter, 0.0)
        self.publish_goal(outside_x, 900)
        time.sleep(1.5)
        self.plan_pub.publish(Empty())
        time.sleep(1.5)
        self.assertEqual(len(self.paths), previous_paths)
        self.assertEqual(len(self.goals), previous_goals)


if __name__ == "__main__":
    rospy.init_node("controller_constraints_test")
    rostest.rosrun("terrain_navigation_ros", "controller_constraints", ControllerConstraintsTest)
