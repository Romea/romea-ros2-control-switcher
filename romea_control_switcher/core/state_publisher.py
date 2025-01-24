from rclpy.node import Node
from visualization_msgs.msg import Marker
from std_msgs.msg import String


class StatePublisher:
    def __init__(self, node: Node, robot_prefix: str):
        self.node = node
        self._state = ""
        self._info = ""

        self.node.declare_parameter("enable_marker", False)
        self.node.declare_parameter("marker_frame", "base_link")

        def param_value(name):
            return self.node.get_parameter(name).get_parameter_value()

        self.marker_enabled = param_value("enable_marker").bool_value
        self.state_pub = self.node.create_publisher(String, "~/state", qos_profile=1)

        if self.marker_enabled:
            frame = param_value("marker_frame").string_value
            frame = robot_prefix + frame
            self.marker_pub = self.node.create_publisher(Marker, "~/marker", qos_profile=1)

            self.marker = Marker()
            self.marker.header.frame_id = frame
            self.marker.type = Marker.TEXT_VIEW_FACING
            self.marker.action = Marker.ADD
            self.marker.ns = self.node.get_namespace()
            self.marker.id = 0
            self.marker.color.r = 0.4
            self.marker.color.g = 0.4
            self.marker.color.b = 0.4
            self.marker.color.a = 1.0

            self.marker.pose.position.x = -1.4
            self.marker.pose.position.y = -3.0
            self.marker.pose.position.z = 0.0
            self.marker.scale.z = 0.5

            self.marker_timer = self.node.create_timer(0.1, lambda: self.publish_marker())

    def publish(self, state=None):
        if state:
            self.state = state
            self.state_pub.publish(String(data=self.state))

        self.publish_marker()

    def publish_marker(self):
        if self.marker_enabled:
            time = self.node.get_clock().now()
            self.marker.text = f"{self.state}\n{self.info}\n{' ':20}"
            self.marker.header.stamp = time.to_msg()
            self.marker_pub.publish(self.marker)

    def get_state(self) -> str:
        return self._state

    def set_state(self, state: str):
        self._state = state

    def get_info(self) -> str:
        return self._info

    def set_info(self, info: str):
        self._info = info

    state = property(get_state, set_state, doc="the name of the state")
    info = property(get_info, set_info, doc="an optional message to show in the marker")
