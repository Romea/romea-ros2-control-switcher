import math
import rclpy
from nav_msgs.msg import Path as NavMsgPath
from romea_path_msgs.srv import PathDivergence

from .fsm import Fsm


class Divergence:
  """ This class compute the divergence between the reference trajectory and
  """

  def __init__(self, subscriber_name: str):
    self.fsm_ = None
    self.divergence = math.inf
    self.path_lateral_deviation_ = rospy.get_param(
        "path_following/path_following/desired_lateral_deviation", default=0.)
    self.path_divergence_service_ = rospy.ServiceProxy(
      "path_following/path_matching/path_divergence", PathDivergence)
    self.traj_sub_ = rospy.Subscriber(subscriber_name, NavMsgPath, self.traj_cb_)


  def traj_cb_(self, msg: NavMsgPath):
    if len(msg.poses):
      try:
        res = self.path_divergence_service_(msg, self.path_lateral_deviation_)
        info = f"div: {res.div:.4}"
        self.divergence = res.div
      except rospy.ServiceException as e:
        # rospy.logwarn('path divergence service failed')
        self.divergence = math.inf
        info = 'div: failed'
    else:
      info = ''
      self.divergence = math.inf

    if self.fsm_:
      self.fsm_.set_info(info)


  def enable_fsm_info(self, fsm: Fsm):
    """ Show the divergence value in rviz by calling fsm.set_info() """
    self.fsm_ = fsm


  def get(self):
    """ return the value of the divergence
    If there is no detection, the value is +inf
    """
    return self.divergence
