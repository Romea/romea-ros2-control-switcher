import rospy
import time

from romea_control_switcher.core import Robot, State, JOY_BUTTON_START, RobotServices, Divergence, InnoScan


move_speed       = 30  # deg/s
scan_speed       = 10  # deg/s
default_angle    = 35
scan_angle_begin = -15
scan_angle_end   = 80

path_steer_topic = "path_following/path_following/cmd_steer"
furrow_steer_topic = "furrow_following/furrow_following/cmd_steer"
path_vel_topic = "path_following/path_following/cmd_vel"
furrow_vel_topic = "furrow_following/furrow_following/cmd_vel"
path_diagnostic = 'path_following/path_matching'
loc_diagnostic = 'localisation/robot_localisation'
furrow_diagnostic = 'furrow_following/furrow_following'

div_threshold_low = rospy.get_param("~div_threshold_low", default=0.2)
div_threshold_high = rospy.get_param("~div_threshold_high", default=0.4)

scan_done = [False]


robot = Robot()
services = RobotServices(furrow_enabled=True)
divergence = Divergence("furrow_following/furrow_following/followed_trajectory")
innoscan = InnoScan()
time.sleep(10)

robot.implement_enabled = True
# robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('down'))
# robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))
robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('up'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('down'))

robot.subscribe_traj_event('zone_exit', 'uturn', 0.0,
    lambda: services.call_furrow_detection('reset'))

def disable_scan_done():
  scan_done[0] = False


robot.subscribe_traj_event('zone_exit', 'scan', -0.2, disable_scan_done)


def scan_zone_entered():
  annotation = robot.get_nearest_annotation('zone_enter', 'scan')
  return not scan_done[0] and annotation and annotation.curvilinear_distance < 0.5


class Stopped(State):
  def __init__(self):
    self.initialized = False

  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.set_cmd_vel_sub(None)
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
    services.call_furrow_following('start')
    services.call_path_following('start')
    self.fsm.transit("stopped")

  def update(self):
    if robot.is_diagnostic_ok(loc_diagnostic):
      self.fsm.transit("stopped")


class Idle(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.set_cmd_vel_sub(None)
    self.update()

  def update(self):
    matching_valid = robot.is_diagnostic_ok(path_diagnostic)

    if scan_zone_entered():
      self.fsm.transit("scan")
      return
    if robot.is_diagnostic_ok(furrow_diagnostic):
      if divergence.get() < div_threshold_low:
        self.fsm.transit('furrow')
        return
      elif not matching_valid:
        self.fsm.transit('furrow')
        return
    if matching_valid:
      self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)

  def update(self):
    if scan_zone_entered():
      self.fsm.transit("scan")
    elif robot.is_diagnostic_ok(furrow_diagnostic) and divergence.get() < div_threshold_low:
      self.fsm.transit('furrow')
    elif not robot.is_diagnostic_ok(path_diagnostic):
      self.fsm.transit('idle')


class Furrow(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(furrow_steer_topic)
    self.fsm.set_cmd_vel_sub(furrow_vel_topic)

  def update(self):
    if scan_zone_entered():
      self.fsm.transit("scan")
    elif not robot.is_diagnostic_ok(furrow_diagnostic):
      self.fsm.transit('idle')
    elif robot.is_diagnostic_ok(path_diagnostic) and divergence.get() > div_threshold_high:
      self.fsm.transit('path')


class ManualFurrow(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(furrow_steer_topic)
    self.fsm.set_cmd_vel_sub(furrow_vel_topic)


class ManualPath(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)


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
    time.sleep(5)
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
  fsm.add_state("furrow", Furrow())
  fsm.add_state("manual_furrow", ManualFurrow())
  fsm.add_state("manual_path", ManualPath())
  fsm.add_state("scan", Scan())
  fsm.add_state("move_lidar", MoveLidar())

  divergence.enable_fsm_info(fsm)
  fsm.start("stopped")
