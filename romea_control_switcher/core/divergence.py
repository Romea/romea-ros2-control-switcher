import math
from nav_msgs.msg import Path as NavMsgPath
from rclpy import Future
from romea_path_msgs.srv import PathDivergence
from rclpy.node import Node


class Divergence:
    """This class compute the divergence between the reference trajectory and a path
    obtained by listening the given topic.
    """

    def __init__(self, node: Node, subscriber_name: str):
        self.divergence = math.nan
        self.node = node
        self.callback_ = None

        # self.path_lateral_deviation_ = rospy.get_param(
        #     "path_following/path_following/desired_lateral_deviation", default=0.)

        # temporary use constant desired_lateral_deviation
        self.path_lateral_deviation = 0.0

        self.node.get_logger().info(f"Creating divergence from topic: {subscriber_name}")

        self.div_client_ = self.node.create_client(
            PathDivergence, "path_matching/path_divergence"
        )
        self.traj_sub_ = self.node.create_subscription(
            NavMsgPath, subscriber_name, self.traj_cb_, qos_profile=1
        )

        self.node.get_logger().info("waiting for path_divergence service...")
        if not self.div_client_.wait_for_service(5.0):
            self.node.get_logger().error("path_divergence service: timeout")

    def traj_cb_(self, msg: NavMsgPath):
        if len(msg.poses):
            request = PathDivergence.Request()
            request.path = msg
            request.offset = self.path_lateral_deviation
            future = self.div_client_.call_async(request)
            future.add_done_callback(self.divergence_result_cb_)
        else:
            self.divergence = math.nan


    def divergence_result_cb_(self, future: Future):
        result = future.result()
        if result:
            self.divergence = result.div
        else:
            self.divergence = math.nan

        if self.callback_:
            self.callback_(self.divergence)


    def set_callback(self, callback):
        """Set a function to call when the divergence value change
            This function will take the divergence value as parameter.
        """
        self.callback_ = callback

    def get(self):
        """return the value of the divergence
        If there is no detection, the value is NaN
        """
        return self.divergence
