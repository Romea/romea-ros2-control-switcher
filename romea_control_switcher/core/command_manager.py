import rclpy
import importlib
from std_msgs.msg import Float64

from . import cmd_mux_client

CMD_MUX_TIMEOUT = 0.3

TOPIC_NAMES = {
    "geometry_msgs/Twist": "cmd_vel",
    "romea_mobile_base_msgs/SkidSteeringCommand": "cmd_skid_steering",
    "romea_mobile_base_msgs/OmniSteeringCommand": "cmd_omni_steering",
    "ackermann_msgs/AckermannDrive": "cmd_steer",
    "romea_mobile_base_msgs/OneAxleSteeringCommand": "cmd_one_axle_steering",
    "four_wheel_steering_msgs/FourWheelSteering": "cmd_4ws",
    "romea_mobile_base_msgs/TwoAxleSteeringCommand": "cmd_two_axle_steering",
}


def get_cmd_type(name: str):
    """Get comand type from string "<package_name>/<command_type>".
    For example, if the function is called with "romea_mobile_base_msgs/SkidSteeringCommand",
    it returns the class SkidSteeringCommand from the python package romea_mobile_base_msgs.msg.
    """
    package_name, cmd_type_name = name.split("/")
    module = importlib.import_module(f"{package_name}.msg")
    return getattr(module, cmd_type_name)


class CommandManager:
    """The aim of this class is to listen several command topics published by various robot control
    programs and to select one of them to be published to the robot interface."""

    def __init__(self, node: rclpy.node.Node):
        self.node = node
        self.external_speed = 0.0

        self.node.declare_parameter("cmd_output.message_type", "")
        self.node.declare_parameter("cmd_output.priority", 10)
        self.node.declare_parameter("use_external_linear_speed", False)

        param = self.node.get_parameter("cmd_output.message_type")
        self.cmd_type_name = param.get_parameter_value().string_value
        if not self.cmd_type_name:
            self.node.get_logger().error("command_manager: missing param cmd_output.message_type")
            raise RuntimeError("missing ROS param cmd_output.message_type")

        self.CmdType = get_cmd_type(self.cmd_type_name)

        param = self.node.get_parameter("cmd_output.priority")
        self.priority = param.get_parameter_value().integer_value

        param = self.node.get_parameter("use_external_linear_speed")
        self.use_external_speed = param.get_parameter_value().bool_value
        if self.use_external_speed:
            self.external_speed_sub = self.node.create_subscription(
                Float64,
                "~/external_linear_speed",
                self._external_speed_callback,
                qos_profile=1,
            )

        self.cmd_sub: rclpy.node.Subscription = None
        self.cmd_pub_topic = f"~/{TOPIC_NAMES[self.cmd_type_name]}"
        self.cmd_pub = self.node.create_publisher(self.CmdType, self.cmd_pub_topic, qos_profile=1)
        cmd_mux_client.subscribe(self.node, self.cmd_pub_topic, self.priority, CMD_MUX_TIMEOUT)

    def subscribe(self, node_name):
        """configure the currently listened command topic.
        :param node_name: the name of node.
            The topic name is automatically resolved using the node name and the message type of the
            publisher. The 'None' value is accepted to disable subscribing
        """
        if self.cmd_sub:
            self.node.destroy_subscription(self.cmd_sub)

        if node_name is not None:
            topic_name = f"{node_name}/{TOPIC_NAMES[self.cmd_type_name]}"
            self.cmd_sub = self.node.create_subscription(
                self.CmdType, topic_name, self._cmd_callback, qos_profile=1
            )
        else:
            self.cmd_sub = None

    def _cmd_callback(self, msg):
        """Callback called by a command subscriber.
        The subscriber can be configured by the set_cmd__sub() method.
        The linear speed of the subscriber message can be altered to enable/disable the movement
        of the robot or can be controlled by another topic.
        """
        if self.use_external_speed:
            msg.speed = self.external_speed

        self.cmd_pub.publish(msg)

    def send_stop(self):
        """Send a stop command on the command topic."""
        # default command has all its parameters set to 0
        cmd = self.CmdType()
        self.cmd_pub.publish(cmd)

    def _external_speed_callback(self, msg: Float64):
        """Callback called by a ~external_linear_speed publisher
        This callback is enabled only if ~use_external_linear_speed is true.
        """
        self.external_speed = msg.data

    def cmd_mux_unsubscribe(self):
        """Release the subscription to cmd_mux
        It is useful if we want to restart the switcher node without restarting cmd_mux
        """
        cmd_mux_client.unsubscribe(self.node, self.cmd_pub_topic)
