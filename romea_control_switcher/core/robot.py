import math
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from rclpy.duration import Duration
import tf2_ros
import tf_transformations as tfs
from tf2_geometry_msgs import PointStamped
from std_msgs.msg import String, Float64
from lifecycle_msgs.srv import ChangeState

from romea_path_msgs.msg import PathAnnotations
from romea_implement_msgs.msg import Command as ImplementCommand

from .diagnostic_listener import DiagnosticListener
from .command_manager import CommandManager
from ..util.ros import get_param


class Robot:
    def __init__(self, node: Node):
        self.node = node

        # self.node.declare_parameter("update_rate", 10.0)
        # self.node.declare_parameter("path_frame_id", "map")
        # self.node.declare_parameter("implement_frame_id", "rear_implement_link")
        # self.node.declare_parameter("implement_point", [1.7, 0.0, 0.0])
        # self.node.declare_parameter("enable_implement", False)
        # self.node.declare_parameter("robot_name", "")
        # self.node.declare_parameter("implement_inverted", False)

        self.update_rate = get_param(self.node, "update_rate", 10.0)
        self.path_frame_id = get_param(self.node, "path_frame_id", "map").string_value
        self.impl_frame_id = str(get_param(self.node, "implement_frame_id", "rear_implement_link"))
        impl_xyz = get_param(self.node, "implement_point", [1.7, 0.0, 0.0]).double_array_value
        self.implement_enabled = get_param(self.node, "enable_implement", False).bool_value
        self.robot_name = get_param(self.node, "robot_name", "").string_value
        self.implement_inverted = get_param(self.node, "implement_inverted", False).bool_value

        self.robot_prefix = self.robot_name
        if len(self.robot_prefix) > 0:
            self.robot_prefix += "_"
        self.impl_frame_id = self.robot_prefix + self.impl_frame_id

        self.task_state = "idle"
        self.previous_task_state = "idle"

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)

        self.impl_point = PointStamped()
        self.impl_point.header.frame_id = self.impl_frame_id
        self.impl_point.point = Point(x=impl_xyz[0], y=impl_xyz[1], z=impl_xyz[2])

        self.impl_distance_from_area = math.nan
        self.implement_last_state = ""

        self.annotations_sub = self.node.create_subscription(
            PathAnnotations, "path_matching/annotations", self.annotations_cb, qos_profile=1
        )
        self.odom_sub = self.node.create_subscription(
            Odometry, "localisation/filtered_odom", self.odom_cb, qos_profile=1
        )
        self.task_state_pub = self.node.create_publisher(String, "task_state", qos_profile=1)
        self.task_state_timer = self.node.create_timer(0.2, self.publish_task_state)
        self.implement_pub = self.node.create_publisher(
            ImplementCommand, "base/implement/rear/command", qos_profile=1
        )

        self.diagnostic_listener = DiagnosticListener(self.node)
        self.diagnostic_listener.set_callback(
            self.diagnostic_callback_, Duration(seconds=0.05)
        )
        self.desired_lin_speed_pub = self.node.create_publisher(
            Float64, "path_following/desired_linear_speed", qos_profile=1
        )

        self.platoon_srv = self.node.create_client(ChangeState, "path_platoon/change_state")

        self.obstacle_callback = None
        self.diagnostic_callback_fn = None
        self.zone_suscribers = {}
        self.annotations = []
        self.zone_suscriber_cooldowns = {}
        self.strong_monitoring_enabled = False

        self.command = CommandManager(self.node)

    def odom_cb(self, odom: Odometry):
        self.position = odom.pose.pose.position
        o = odom.pose.pose.orientation
        roll, pitch, yaw = tfs.euler_from_quaternion((o.x, o.y, o.z, o.w))
        self.orientation = yaw
        self.linear_speed = odom.twist.twist.linear.z

    def work_cb(self):
        try:
            ps = self.tf_buffer.transform(self.impl_point, self.path_frame_id)
        except (tf2_ros.ExtrapolationException, tf2_ros.TimeoutException) as e:
            self.node.get_logger().warn(f"failed to update robot: {e}")
            return
        except tf2_ros.TransformException:
            return

        point_tuple = (ps.point.x, ps.point.y)
        self.impl_distance_from_area = self.work_area.distance(point_tuple)
        # rospy.loginfo(f"distance from work area: {self.impl_distance_from_area:7.4}")

        if self.impl_distance_from_area > 1e-4 and self.task_state != "idle":
            self.on_work_area_exit()

        if self.impl_distance_from_area < 1e-4 and self.task_state != "working":
            self.on_work_area_enter()
            self.node.get_logger().info(f"task state: {self.task_state}")

    def publish_task_state(self):
        self.task_state_pub.publish(String(data=self.task_state))

    def on_work_area_enter(self):
        self.update_task_state("working")
        self.node.get_logger().info(f"entering work area, task state: {self.task_state}")
        self.move_implement("down")

    def on_work_area_exit(self):
        self.update_task_state("idle")
        self.node.get_logger().info(f"exiting work area, task state: {self.task_state}")
        self.move_implement("up")

    def update_task_state(self, state: str):
        self.task_state = state
        self.publish_task_state()

    def set_diagnostic_callback(self, callback):
        self.diagnostic_callback_fn = callback

    def diagnostic_callback_(self, diagnostics: dict):
        if "safety" in diagnostics and not diagnostics["safety"].is_ok():
            self.node.get_logger().info("obstacle detected")
            if self.obstacle_callback:
                self.node.get_logger().info("call self.obstacle_callback()")
                self.obstacle_callback()

        if self.diagnostic_callback_fn:
            self.diagnostic_callback_fn(diagnostics)

    def annotations_cb(self, msg: PathAnnotations):
        self.annotations = msg.annotations
        for a in self.annotations:
            if (a.type, a.value) in self.zone_suscribers:
                dist, callback = self.zone_suscribers[a.type, a.value]
                if a.curvilinear_distance < dist:
                    if (a.type, a.value) not in self.zone_suscriber_cooldowns:
                        callback()
                    self.zone_suscriber_cooldowns[a.type, a.value] = 2

        # decrement all subscriber cooldown and remove it if null
        keys_to_pop = []
        for key in self.zone_suscriber_cooldowns.keys():
            self.zone_suscriber_cooldowns[key] -= 1
            if self.zone_suscriber_cooldowns[key] <= 0:
                keys_to_pop.append(key)
        for key in keys_to_pop:
            self.zone_suscriber_cooldowns.pop(key)

    def get_nearest_annotation(self, type: str, value: str):
        """return the nearest annotation with the specified type and value or None"""
        min_dist = math.inf
        min_a = None

        for a in self.annotations:
            if a.type == type and a.value == value:
                if a.curvilinear_distance < min_dist:
                    min_dist = a.curvilinear_distance
                    min_a = a

        return min_a

    def subscribe_traj_event(self, type: str, value: str, dist: float, fn):
        self.zone_suscribers[type, value] = dist, fn

    def move_implement(self, state: str):
        if not self.implement_enabled or state == self.implement_last_state:
            return

        self.node.get_logger().info(f"new implement state: {state}")

        msg = ImplementCommand()
        if self.implement_inverted:
            msg.command = msg.GO_TO_ANCHOR_HIGH if state == "down" else msg.GO_TO_ANCHOR_LOW
        else:
            msg.command = msg.GO_TO_ANCHOR_HIGH if state == "up" else msg.GO_TO_ANCHOR_LOW
        self.implement_pub.publish(msg)

        self.implement_last_state = state

    def stop_implement(self):
        msg = ImplementCommand()
        msg.command = msg.STOP
        self.implement_pub.publish(msg)

    def is_implement_down(self):
        return self.implement_last_state == "down"

    def is_diagnostic_ok(self, key: str) -> bool:
        """Return true if the diagnostic is in OK state
        :param key: the name of the diagnostic (without the robot prefix)
            The robot prefix is automatically resolved based on this node namespace.
        """
        name = f"{self.node.get_namespace()}/{key}"
        diagnostics = self.diagnostic_listener.diagnostics
        return name in diagnostics and diagnostics[name].is_ok()

    def set_desired_linear_speed(self, speed: float):
        self.desired_lin_speed_pub.publish(Float64(speed))

    def set_platoon_activated(self, activated: bool, result_callback=None) -> bool:
        """Try to activate/deactivate the platoon node if the service is ready
        Return false if the service is not ready or the request failed
        """
        if not self.platoon_srv.service_is_ready():
            self.node.get_logger().warn("platoon lifecycle service is not available")
            return False

        request = ChangeState.Request()
        request.transition.label = "activate" if activated else "deactivate"
        self.node.get_logger().info(f"platoon: request state: {request.transition.label}")

        future = self.platoon_srv.call_async(request)
        if result_callback is not None:
            future.add_done_callback(lambda f: result_callback(f.result().success))
