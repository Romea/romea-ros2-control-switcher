import math
from romea_control_switcher.core import *
import rospy
import actionlib
import edge_following_msgs.msg
from edge_following_msgs.msg import EdgesState
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module


edge_side = rospy.get_param("~edge_side", default="right")
edge_deviation_threshold_low = rospy.get_param("~edge/deviation_threshold_low", default=.15)
edge_deviation_threshold_high = rospy.get_param("~edge/deviation_threshold_high", default=.5)
edge_nb_points_min_high = rospy.get_param("~edge/nb_points_min_high", default=10)
edge_nb_points_min_low = rospy.get_param("~edge/nb_points_min_low", default=3)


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
    self.fsm.transit("joy_start")


class JoyStart(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()
    self.fsm.joy_action = self.joy_action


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
      self.fsm.transit("joy_start")


class Path(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")

    self.edges_state_sub = rospy.Subscriber(
      "edge_following/following/edges_state", EdgesState, self.edge_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edges_state_sub.unregister()


  def edge_cb(self, msg: EdgesState):
    if edge_side == 'right':
      if not math.isinf(msg.right_traj_deviation):
        self.fsm.set_info(f"R dev: {msg.right_traj_deviation:.4}")
      else:
        self.fsm.set_info('')
      if msg.follow_line == 'right' \
          and msg.right_size >= edge_nb_points_min_high \
          and msg.right_traj_deviation < edge_deviation_threshold_low:
        self.fsm.transit("edge")

    if edge_side == 'left':
      if not math.isinf(msg.left_traj_deviation):
        self.fsm.set_info(f"L dev: {msg.left_traj_deviation:.4}")
      else:
        self.fsm.set_info('')
      if msg.follow_line == 'left' \
          and msg.left_size >= edge_nb_points_min_high \
          and msg.left_traj_deviation < edge_deviation_threshold_low:
        self.fsm.transit("edge")


class Edge(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("edge_following/following/cmd_steer")

    self.edges_state_sub = rospy.Subscriber(
      "edge_following/following/edges_state", EdgesState, self.edge_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edges_state_sub.unregister()


  def edge_cb(self, msg: EdgesState):
    if edge_side == 'right':
      if not math.isinf(msg.right_traj_deviation):
        self.fsm.set_info(f"R dev: {msg.right_traj_deviation:.4}")
      else:
        self.fsm.set_info('')
      if msg.follow_line != 'right' \
          or msg.right_size < edge_nb_points_min_low \
          or msg.right_traj_deviation > edge_deviation_threshold_high:
        self.fsm.transit("path")

    if edge_side == 'left':
      if not math.isinf(msg.left_traj_deviation):
        self.fsm.set_info(f"L dev: {msg.left_traj_deviation:.4}")
      else:
        self.fsm.set_info('')
      if msg.follow_line != 'left' \
          or msg.left_size < edge_nb_points_min_low \
          or msg.left_traj_deviation > edge_deviation_threshold_high:
        self.fsm.transit("path")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("joy_start", JoyStart())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.start("localisation")
