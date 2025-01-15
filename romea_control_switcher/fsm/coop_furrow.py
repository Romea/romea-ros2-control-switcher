import rospy
from std_srvs.srv import SetBool

from romea_control_switcher.core import Robot, State, JOY_BUTTON_START, RobotServices, Divergence


path_steer_topic = "path_following/path_following/cmd_steer"
path_vel_topic = "path_following/path_following/cmd_vel"
furrow_steer_topic = "furrow_following/furrow_following/cmd_steer"
furrow_vel_topic = "furrow_following/furrow_following/cmd_vel"
path_diagnostic = 'path_following/path_matching'
loc_diagnostic = 'localisation/robot_localisation'
furrow_diagnostic = 'furrow_following/furrow_following'

# div_threshold_low = rospy.get_param("~div_threshold_low", default=0.4)
# div_threshold_high = rospy.get_param("~div_threshold_high", default=0.8)
div_threshold_low = 0.2
div_threshold_high = 0.35

robot = Robot()
services = RobotServices(furrow_enabled=True)
divergence = Divergence("furrow_following/furrow_following/followed_trajectory")
uturn_service = rospy.ServiceProxy("/uturn_manager/lock", SetBool)
uturn_service.wait_for_service()
uturn_offset = 1.0  # meters

robot.implement_enabled = False
robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('down'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))

def uturn_zone_entered():
  annotation = robot.get_nearest_annotation('zone_enter', 'uturn')
  return annotation and annotation.curvilinear_distance < uturn_offset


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

    if uturn_zone_entered():
      return self.fsm.transit('wait_uturn')
    if robot.is_diagnostic_ok(furrow_diagnostic):
      if divergence.get() < div_threshold_low:
        return self.fsm.transit('furrow')
      if not matching_valid:
        return self.fsm.transit('furrow')
    if matching_valid:
      return self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)

  def update(self):
    if uturn_zone_entered():
      self.fsm.transit('wait_uturn')
    elif robot.is_diagnostic_ok(furrow_diagnostic) and divergence.get() < div_threshold_low:
      self.fsm.transit('furrow')
    elif not robot.is_diagnostic_ok(path_diagnostic):
      self.fsm.transit('idle')


class Furrow(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(furrow_steer_topic)
    self.fsm.set_cmd_vel_sub(furrow_vel_topic)

  def update(self):
    if uturn_zone_entered():
      self.fsm.transit('wait_uturn')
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


class WaitUturn(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.set_cmd_vel_sub(None)
    self.fsm.send_stop_cmd()

  def update(self):
    res = uturn_service(True)
    if res.success:
      self.fsm.transit('uturn')


class Uturn(State):
  def on_entry(self):
    self.external_speed_state = self.fsm.use_external_speed
    self.fsm.use_external_speed = False
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)

  def on_exit(self):
    uturn_service(False)
    self.fsm.use_external_speed = self.external_speed_state

  def update(self):
    annotation = robot.get_nearest_annotation('zone_exit', 'uturn')
    if annotation and annotation.curvilinear_distance < uturn_offset:
      self.fsm.transit('idle')



def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("path", Path())
  fsm.add_state("furrow", Furrow())
  fsm.add_state("manual_furrow", ManualFurrow())
  fsm.add_state("manual_path", ManualPath())
  fsm.add_state("wait_uturn", WaitUturn())
  fsm.add_state("uturn", Uturn())

  divergence.enable_fsm_info(fsm)
  fsm.start("stopped")
