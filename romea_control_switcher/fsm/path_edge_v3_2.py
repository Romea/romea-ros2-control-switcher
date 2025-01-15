import rospy
import actionlib
import edge_following_msgs.msg
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module
from nav_msgs.msg import Path as NavMsgPath
from romea_path_msgs.srv import PathDivergence

from romea_control_switcher.core import *

div_threshold_low = rospy.get_param("~div_threshold_low", default=0.7)
div_threshold_high = rospy.get_param("~div_threshold_high", default=1.4)
edge_side = rospy.get_param("~edge_side", default="right")
path_lateral_deviation = rospy.get_param(
    "path_following/path_following/desired_lateral_deviation", default=0.)

robot = Robot()
robot.implement_enabled = False

robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('down'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))


class Localisation(State):
  def __init__(self):
    self.loc_action = actionlib.SimpleActionClient("localisation/robot_localisation/fsm_action",
      fsm_module.SimpleRequestAction)
    self.loc_action.wait_for_server()

    rospy.wait_for_service("edge_following/following/fsm_service")

    self.edge_detection_action = actionlib.SimpleActionClient(
      "edge_following/detection/fsm_action",
      edge_following_msgs.msg.EdgeDetectionAction)
    self.edge_detection_action.wait_for_server()


  def on_entry(self):
    goal = fsm_module.SimpleRequestGoal("wait_localisation_running", "")
    self.loc_action.send_goal(goal, done_cb=self.loc_running_cb)

    edge_following_service = rospy.ServiceProxy("edge_following/following/fsm_service", FSMService)
    edge_following_service("follow_line", edge_side)

    goal = edge_following_msgs.msg.EdgeDetectionGoal("start", "")
    self.edge_detection_action.send_goal(goal)


  def on_exit(self):
    self.loc_action.cancel_all_goals()
    self.edge_detection_action.cancel_all_goals()


  def loc_running_cb(self, action_state, result):
    self.fsm.transit("stopped")


class Stopped(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()
    self.fsm.joy_action = self.joy_action
    rospy.loginfo("Stopped.on_entry()")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_START]:
      self.fsm.transit("path_matching")


class PathMatching(State):
  def __init__(self):
    self.path_matching_action = actionlib.SimpleActionClient(
      "path_following/path_matching/fsm_action",
      romea_path_msgs.msg.MatchingAction)
    self.path_matching_action.wait_for_server()


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    goal2 = romea_path_msgs.msg.MatchingGoal("wait_matching", "")
    self.path_matching_action.send_goal(goal2, done_cb=self.matching_cb)

    # start edge following
    edge_following_service = rospy.ServiceProxy(
      "edge_following/following/fsm_service", FSMService)
    edge_following_service("start", "")

    # start path following
    path_following_service = rospy.ServiceProxy(
      "path_following/path_following/fsm_service", FSMService)
    path_following_service("start", "")


  def on_exit(self):
    self.path_matching_action.cancel_all_goals()


  def matching_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("stopped")


class Path(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_matching/path_divergence")


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")

    self.path_service = rospy.ServiceProxy(
      "path_following/path_matching/path_divergence", PathDivergence)

    self.edge_traj_sub = rospy.Subscriber(
      "edge_following/following/followed_trajectory", NavMsgPath, self.traj_cb)


  def on_exit(self):
    self.edge_traj_sub.unregister()


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("stopped")


  def traj_cb(self, msg: NavMsgPath):
    if len(msg.poses):
      try:
        res = self.path_service(msg, path_lateral_deviation)
        self.fsm.set_info(f"div: {res.div:.4}")
        if res.div < div_threshold_low:
          self.fsm.transit("edge")
      except rospy.ServiceException as e:
        # rospy.logwarn('path divergence service failed')
        self.fsm.set_info('div: failed')
    else:
      self.fsm.set_info('')


class Edge(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_matching/path_divergence")


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("edge_following/following/cmd_steer")

    self.path_service = rospy.ServiceProxy(
      "path_following/path_matching/path_divergence", PathDivergence)

    self.edge_traj_sub = rospy.Subscriber(
      "edge_following/following/followed_trajectory", NavMsgPath, self.traj_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("stopped")


  def on_exit(self):
    self.edge_traj_sub.unregister()


  def traj_cb(self, msg: NavMsgPath):
    if len(msg.poses):
      try:
        res = self.path_service(msg, path_lateral_deviation)
        self.fsm.set_info(f"div: {res.div:.4}")
        if res.div > div_threshold_high:
          self.fsm.transit("path")
      except rospy.ServiceException as e:
        # rospy.logwarn('path divergence service failed')
        self.fsm.set_info('div: failed')
        self.fsm.transit("path")
    else:
      self.fsm.transit("path")
      self.fsm.set_info('')


class ManualEdge(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("edge_following/following/cmd_steer")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("stopped")


class ManualPath(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("stopped")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("stopped", Stopped())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.add_state("manual_edge", ManualEdge())
  fsm.add_state("manual_path", ManualPath())
  fsm.start("localisation")
