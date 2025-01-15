from romea_control_switcher.core import Robot, State, JOY_BUTTON_START, RobotServices


path_steer_topic = "path_following/path_following/cmd_steer"
path_vel_topic = "path_following/path_following/cmd_vel"
path_diagnostic = 'path_following/path_matching'
loc_diagnostic = 'localisation/robot_localisation'

robot = Robot()
services = RobotServices()

robot.implement_enabled = True
# robot.implement_enabled = False
robot.subscribe_traj_event('zone_enter', 'work', 1., lambda: robot.move_implement('down'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))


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
    if matching_valid:
      self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)

  def update(self):
    if not robot.is_diagnostic_ok(path_diagnostic):
      self.fsm.transit('idle')



class ManualPath(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)
    self.fsm.set_cmd_vel_sub(path_vel_topic)


def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("path", Path())
  fsm.add_state("manual_path", ManualPath())

  fsm.start("stopped")
