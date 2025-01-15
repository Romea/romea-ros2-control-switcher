from romea_control_switcher.core import *
import rospy
import actionlib
import edge_following_msgs.msg
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module


class Localisation(State):
  def __init__(self):
    self.loc_action = actionlib.SimpleActionClient("localisation/robot_localisation/fsm_action", 
      fsm_module.SimpleRequestAction)
    self.loc_action.wait_for_server()


  def on_entry(self):
    goal = fsm_module.SimpleRequestGoal("wait_localisation_running", "")
    self.loc_action.send_goal(goal, done_cb=self.loc_running_cb)


  def on_exit(self):
    self.loc_action.cancel_all_goals()


  def loc_running_cb(self, action_state, result):
    if result:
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
    rospy.wait_for_service("furrow_following/detection/fsm_service")

    self.path_matching_action = actionlib.SimpleActionClient(
      "path_following/path_matching/fsm_action",
      romea_path_msgs.msg.MatchingAction)
    self.path_matching_action.wait_for_server()

    self.furrow_following_action = actionlib.SimpleActionClient(
      "furrow_following/detection/fsm_action",
      romea_fsm_msgs.msg.SimpleRequestAction)
    self.furrow_following_action.wait_for_server()


  def on_entry(self):
    furrow_detection_service = rospy.ServiceProxy(
      "furrow_following/detection/fsm_service", FSMService)
    furrow_detection_service("start", "")

    goal = romea_path_msgs.msg.MatchingGoal("wait_matching", "")
    self.path_matching_action.send_goal(goal, done_cb=self.matching_cb)

    goal = romea_fsm_msgs.msg.SimpleRequestGoal("wait_double_furrow", "")
    self.furrow_following_action.send_goal(goal, done_cb=self.furrow_cb)

    # start furrow following
    furrow_following_service = rospy.ServiceProxy(
      "furrow_following/furrow_following/fsm_service", FSMService)
    furrow_following_service("start", "")

    # start path following
    path_following_service = rospy.ServiceProxy(
      "path_following/path_following/fsm_service", FSMService)
    path_following_service("start", "")


  def on_exit(self):
    self.path_matching_action.cancel_all_goals()
    self.furrow_following_action.cancel_all_goals()


  def matching_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")
         

  def furrow_cb(self, action_state, result):
    if result:
      self.fsm.transit("furrow")


class Path(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_following/fsm_service")

    self.furrow_following_action = actionlib.SimpleActionClient(
      "furrow_following/detection/fsm_action",
      romea_fsm_msgs.msg.SimpleRequestAction)
    self.furrow_following_action.wait_for_server()


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")

    goal = romea_fsm_msgs.msg.SimpleRequestGoal("wait_double_furrow", "")
    self.furrow_following_action.send_goal(goal, done_cb=self.detection_cb)


  def on_exit(self):
    self.furrow_following_action.cancel_all_goals()


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")
         

  def detection_cb(self, action_state, result):
    if result:
      self.fsm.transit("furrow")


class Furrow(State):
  def __init__(self):
    rospy.wait_for_service("furrow_following/furrow_following/fsm_service")

    self.furrow_following_action = actionlib.SimpleActionClient(
      "furrow_following/detection/fsm_action",
      romea_fsm_msgs.msg.SimpleRequestAction)
    self.furrow_following_action.wait_for_server()


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("furrow_following/furrow_following/cmd_steer")

    goal = romea_fsm_msgs.msg.SimpleRequestGoal("wait_no_furrow", "")
    self.furrow_following_action.send_goal(goal, done_cb=self.detection_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.furrow_following_action.cancel_all_goals()


  def detection_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("joy_start", JoyStart())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("furrow", Furrow())
  fsm.start("localisation")
