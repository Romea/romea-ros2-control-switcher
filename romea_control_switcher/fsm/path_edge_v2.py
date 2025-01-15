from romea_control_switcher.core import *
import rospy
import actionlib
import edge_following_msgs.msg
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module
import romea_fsm_msgs


edge_side = rospy.get_param("~edge_side", default="right")

robot = Robot()
robot.load_work_area('montoldre_demo1.json')
robot.implement_enabled = True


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
    self.edge_detection_action = actionlib.SimpleActionClient(
      "edge_following/detection/fsm_action",
      edge_following_msgs.msg.EdgeDetectionAction)
    self.edge_detection_action.wait_for_server()

    self.path_matching_action = actionlib.SimpleActionClient(
      "path_following/path_matching/fsm_action",
      romea_path_msgs.msg.MatchingAction)
    self.path_matching_action.wait_for_server()
        

  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    goal = edge_following_msgs.msg.EdgeDetectionGoal()
    goal.command = "wait_detection_" + edge_side
    self.edge_detection_action.send_goal(goal, done_cb=self.edge_cb)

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
    self.edge_detection_action.cancel_all_goals()
    self.path_matching_action.cancel_all_goals()


  def edge_cb(self, action_state, result):
    if result:
      self.fsm.transit("edge")


  def matching_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


class Path(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_following/fsm_service")

    self.edge_following_action = actionlib.SimpleActionClient(
      "edge_following/following/fsm_action",
      romea_fsm_msgs.msg.SimpleRequestAction)
    self.edge_following_action.wait_for_server()


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")

    goal = romea_fsm_msgs.msg.SimpleRequestGoal("wait_%s_deviation_below" % edge_side, "")
    self.edge_following_action.send_goal(goal, done_cb=self.detection_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edge_following_action.cancel_all_goals()


  def detection_cb(self, action_state, result):
    if result:
      self.fsm.transit("edge")


class Edge(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_following/fsm_service")

    self.edge_following_action = actionlib.SimpleActionClient(
      "edge_following/following/fsm_action",
      romea_fsm_msgs.msg.SimpleRequestAction)
    self.edge_following_action.wait_for_server()


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("edge_following/following/cmd_steer")

    goal = romea_fsm_msgs.msg.SimpleRequestGoal("wait_%s_deviation_above" % edge_side, "")
    self.edge_following_action.send_goal(goal, done_cb=self.detection_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.edge_following_action.cancel_all_goals()


  def detection_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("joy_start", JoyStart())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.start("localisation")
