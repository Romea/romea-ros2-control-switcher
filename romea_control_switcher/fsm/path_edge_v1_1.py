import math
from romea_control_switcher.core import *
import rospy
import actionlib
import edge_following_msgs.msg
from edge_following_msgs.msg import EdgesStamped
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module


edge_side = rospy.get_param("~edge_side", default="right")
edge_nb_points_min_high = rospy.get_param("~edge/nb_points_min_high", default=10)
edge_nb_points_min_low = rospy.get_param("~edge/nb_points_min_low", default=3)
edge_line_width_high = rospy.get_param('~edge/line_width_high', default=1.8)
edge_line_width_low = rospy.get_param('~edge/line_width_low', default=1.5)


def compute_width(array):
  if not len(array):
    return math.nan

  min = array[0]
  max = array[0]
  for e in array[1:]:
    if e < min: min = e
    if e > max: max = e
  return max - min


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
    self.edge_sub = rospy.Subscriber("edge_following/edges", EdgesStamped, self.edge_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edge_sub.unregister()


  def edge_cb(self, msg: EdgesStamped):
    if edge_side == 'right':
      width = compute_width(msg.edges.rgt_obj_coord_y)
      if not math.isnan(width):
        self.fsm.set_info(f"R width: {width:.4}")
      else:
        self.fsm.set_info('')
      if len(msg.edges.rgt_obj_coord_y) >= edge_nb_points_min_high and width < edge_line_width_low:
        self.fsm.transit("edge")

    if edge_side == 'left':
      width = compute_width(msg.edges.lft_obj_coord_y)
      if not math.isnan(width):
        self.fsm.set_info(f"L width: {width:.4}")
      else:
        self.fsm.set_info('')
      self.fsm.set_info(f"L width: {width:.4}")
      if len(msg.edges.lft_obj_coord_y) >= edge_nb_points_min_high and width < edge_line_width_low:
        self.fsm.transit("edge")


class Edge(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("edge_following/following/cmd_steer")
    self.edge_sub = rospy.Subscriber("edge_following/edges", EdgesStamped, self.edge_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edge_sub.unregister()


  def edge_cb(self, msg: EdgesStamped):
    if edge_side == 'right':
      width = compute_width(msg.edges.rgt_obj_coord_y)
      if not math.isnan(width):
        self.fsm.set_info(f"R width: {width:.4}")
      else:
        self.fsm.set_info('')
      if len(msg.edges.rgt_obj_coord_y) < edge_nb_points_min_low or width > edge_line_width_high:
        self.fsm.transit("path")

    if edge_side == 'left':
      width = compute_width(msg.edges.lft_obj_coord_y)
      if not math.isnan(width):
        self.fsm.set_info(f"L width: {width:.4}")
      else:
        self.fsm.set_info('')
      if len(msg.edges.lft_obj_coord_y) < edge_nb_points_min_low or width > edge_line_width_low:
        self.fsm.transit("path")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("joy_start", JoyStart())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.start("localisation")
