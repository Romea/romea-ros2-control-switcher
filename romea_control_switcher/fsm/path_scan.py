import rospy

from romea_control_switcher.core import Robot, RobotServices, State, JOY_BUTTON_START
from romea_innoscan_msgs.msg import Scan as MsgScan
from std_msgs.msg import Float64


default_angle    = 10
scan_angle_begin = -12
scan_angle_end   = 80
scan_period = 33

path_steer_topic = "path_following/path_following/cmd_steer"
edge_steer_topic = "edge_following/following/cmd_steer"
path_diagnostic  = 'path_following/path_matching'
loc_diagnostic   = 'localisation/robot_localisation'
edge_diagnostic  = 'edge_following/following'

div_threshold_low = rospy.get_param("~div_threshold_low", default=0.7)
div_threshold_high = rospy.get_param("~div_threshold_high", default=1.4)
edge_side = rospy.get_param("~edge_side", default="right")

scan_done = [False]

robot = Robot()
services = RobotServices()

def disable_scan_done():
  scan_done[0] = False


robot.subscribe_traj_event('zone_exit', 'scan', -0.2, disable_scan_done)

robot.implement_enabled = False

def loc_and_matching_ok():
  return robot.is_diagnostic_ok(path_diagnostic) and robot.is_diagnostic_ok(loc_diagnostic)

def scan_zone_entered():
  annotation = robot.get_nearest_annotation('zone_enter', 'scan')
  return not scan_done[0] and annotation and annotation.curvilinear_distance < 0.5


class Stopped(State):
  def __init__(self):
    self.initialized = False

  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()

    # if not robot.is_diagnostic_ok(loc_diagnostic):
    if not self.initialized:
      self.initialized = True
      self.fsm.transit('initialization')

  def update(self):
    if self.fsm.is_button_pressed(JOY_BUTTON_START):
      self.fsm.transit("idle")


class Initialization(State):
  def on_entry(self):
    services.call_path_following('start')
    self.fsm.transit("stopped")

  def update(self):
    if robot.is_diagnostic_ok(loc_diagnostic):
      self.fsm.transit("stopped")


class Idle(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.update()

  def update(self):
    matching_valid = robot.is_diagnostic_ok(path_diagnostic)

    if scan_zone_entered():
      self.fsm.transit("scan")
    elif matching_valid:
      self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)

  def update(self):
    if scan_zone_entered():
      self.fsm.transit("scan")
    elif not robot.is_diagnostic_ok(path_diagnostic):
      self.fsm.transit('idle')


class Scan(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()

    pub = rospy.Publisher("innoscan/scan", MsgScan, queue_size=1, latch=True)
    scan = MsgScan()
    scan.angle_begin = scan_angle_begin
    scan.angle_end = scan_angle_end
    pub.publish(scan)
    self.start_time = rospy.Time.now()

    scan_done[0] = True

  def update(self):
    time = rospy.Time.now()
    if (time - self.start_time).to_sec() > scan_period:
      self.fsm.transit("idle")


class MoveLidar(State):
  def on_entry(self):
    pub = rospy.Publisher("innoscan/goto", Float64, queue_size=1, latch=True)
    pub.publish(Float64(default_angle))
    self.start_time = rospy.Time.now()

  def update(self):
    time = rospy.Time.now()
    if (time - self.start_time).to_sec() > 3:
      self.fsm.transit("idle")



def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("path", Path())
  fsm.add_state("scan", Scan())
  fsm.add_state("move_lidar", MoveLidar())

  # robot.subscribe_traj_event('zone_enter', 'scan', 0.5, lambda: fsm.transit("scan"))

  fsm.start("stopped")
