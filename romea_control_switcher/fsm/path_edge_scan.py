import rospy

from romea_control_switcher.core import Robot, RobotServices, State, JOY_BUTTON_START, Divergence, InnoScan

move_speed       = 30  # deg/s
scan_speed       = 20  # deg/s
default_angle    = 0
scan_angle_begin = -10
scan_angle_end   = 90

path_steer_topic = "path_following/path_following/cmd_steer"
edge_steer_topic = "edge_following/following/cmd_steer"
path_diagnostic = 'path_following/path_matching'
loc_diagnostic = 'localisation/robot_localisation'
edge_diagnostic = 'edge_following/following'

div_threshold_low = 0.4
div_threshold_high = 0.8
edge_side = 'left'

scan_done = [False]

robot = Robot()
services = RobotServices(edge_enabled=True)
divergence = Divergence("edge_following/following/followed_trajectory")
innoscan = InnoScan()

robot.implement_enabled = False
robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('down'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))

def disable_scan_done():
  scan_done[0] = False


robot.subscribe_traj_event('zone_exit', 'scan', -0.2, disable_scan_done)

def matching_ok():
  return robot.is_diagnostic_ok(path_diagnostic)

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
    services.call_edge_detection('start')
    services.call_edge_following('follow_line', edge_side)
    services.call_edge_following('start')
    services.call_path_following('start')
    # innoscan.set_speed(move_speed)
    # innoscan.move_to(default_angle)

  def update(self):
    self.fsm.transit("stopped")
  #   position = innoscan.get_position()
  #   if abs(position - default_angle) < 0.5:
  #     self.fsm.transit("stopped")


class Idle(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.update()

  def update(self):
    matching_valid = matching_ok()

    if scan_zone_entered():
      self.fsm.transit("scan")
    elif divergence.get() < div_threshold_low:
      self.fsm.transit('edge')
    elif not matching_valid and robot.is_diagnostic_ok(edge_diagnostic):
      self.fsm.transit('edge')
    elif matching_valid:
      self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)

  def update(self):
    if scan_zone_entered():
      self.fsm.transit("scan")
    elif divergence.get() < div_threshold_low:
      self.fsm.transit('edge')
    elif not matching_ok():
      self.fsm.transit('idle')


class Edge(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(edge_steer_topic)

  def update(self):
    if scan_zone_entered():
      self.fsm.transit("scan")
    elif not robot.is_diagnostic_ok(edge_diagnostic):
      self.fsm.transit('idle')
    elif matching_ok() and divergence.get() > div_threshold_high:
      self.fsm.transit('path')


class ManualEdge(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(edge_steer_topic)


class ManualPath(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)


class Scan(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()

    innoscan.set_speed(scan_speed)
    innoscan.start_scan(scan_angle_begin, scan_angle_end)
    self.start_time = rospy.Time.now()

    scan_done[0] = True

  def update(self):
    if innoscan.check_scan_ended():
      self.fsm.transit("move_lidar")


class MoveLidar(State):
  def on_entry(self):
    innoscan.set_speed(move_speed)
    innoscan.move_to(default_angle)

  def update(self):
    position = innoscan.get_position()
    if abs(position - default_angle) < 0.5:
      self.fsm.transit("idle")


def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.add_state("manual_edge", ManualEdge())
  fsm.add_state("manual_path", ManualPath())
  fsm.add_state("scan", Scan())
  fsm.add_state("move_lidar", MoveLidar())

  divergence.enable_fsm_info(fsm)
  fsm.start("stopped")
