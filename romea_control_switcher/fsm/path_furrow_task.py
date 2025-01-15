from romea_control_switcher.core import *
import rospy
import actionlib
import edge_following_msgs.msg
import romea_path_msgs.msg
from romea_fsm_msgs.srv import FSMService
import romea_fsm_msgs.msg as fsm_module
from nav_msgs.msg import Path as NavMsgPath
from romea_path_msgs.srv import PathDivergence

div_threshold_low = rospy.get_param("~div_threshold_low", default=0.7)
div_threshold_high = rospy.get_param("~div_threshold_high", default=1.4)
robot = Robot('montoldre_plot2.json')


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
    robot.implement_enabled = False
    robot.on_work_area_exit()


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      robot.implement_srv("up", "")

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
    goal = romea_path_msgs.msg.MatchingGoal("wait_matching", "")
    self.path_matching_action.send_goal(goal, done_cb=self.matching_cb)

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


  def matching_cb(self, action_state, result):
    if result:
      self.fsm.transit("path")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


class Path(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_matching/path_divergence")


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")

    self.path_service = rospy.ServiceProxy(
      "path_following/path_matching/path_divergence", PathDivergence)

    self.furrow_traj_sub = rospy.Subscriber(
      "furrow_following/furrow_following/followed_trajectory", NavMsgPath, self.traj_cb)


  def on_exit(self):
    self.furrow_traj_sub.unregister()


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def traj_cb(self, msg: NavMsgPath):
    if len(msg.poses):
      try:
        res = self.path_service(msg)
        self.fsm.set_info(f"div: {res.div:.4}")
        if res.div < div_threshold_low:
          self.fsm.transit("furrow")
      except rospy.ServiceException as e:
        rospy.logwarn('path divergence service failed')


class Furrow(State):
  def __init__(self):
    rospy.wait_for_service("path_following/path_matching/path_divergence")


  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("furrow_following/furrow_following/cmd_steer")

    self.path_service = rospy.ServiceProxy(
      "path_following/path_matching/path_divergence", PathDivergence)

    self.furrow_traj_sub = rospy.Subscriber(
      "furrow_following/furrow_following/followed_trajectory", NavMsgPath, self.traj_cb)


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


  def on_exit(self):
    self.furrow_traj_sub.unregister()


  def traj_cb(self, msg: NavMsgPath):
    if len(msg.poses):
      try:
        res = self.path_service(msg)
        self.fsm.set_info(f"div: {res.div:.4}")
        if res.div > div_threshold_high:
          self.fsm.transit("path")
      except rospy.ServiceException as e:
        rospy.logwarn('path divergence service failed')


class ManualFurrow(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("furrow_following/furrow_following/cmd_steer")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


class ManualPath(State):
  def on_entry(self):
    self.fsm.joy_action = self.joy_action
    self.fsm.set_cmd_steer_sub("path_following/path_following/cmd_steer")


  def joy_action(self, msg):
    if msg.buttons[JOY_BUTTON_STOP]:
      self.fsm.transit("joy_start")


def load(fsm):
  fsm.add_state("localisation", Localisation())
  fsm.add_state("joy_start", JoyStart())
  fsm.add_state("path_matching", PathMatching())
  fsm.add_state("path", Path())
  fsm.add_state("furrow", Furrow())
  fsm.add_state("manual_furrow", ManualFurrow())
  fsm.add_state("manual_path", ManualPath())
  fsm.start("localisation")
