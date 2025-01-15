import rospy

from romea_control_switcher.core import Robot, RobotServices, State, JOY_BUTTON_START, Divergence


path_steer_topic = "path_following/path_following/cmd_steer"
edge_steer_topic = "edge_following/following/cmd_steer"
path_diagnostic = 'path_following/path_matching'
loc_diagnostic = 'localisation/robot_localisation'
edge_diagnostic = 'edge_following/following'

div_threshold_low = 0.3
div_threshold_high = 0.6
edge_side = 'left'

robot = Robot()
services = RobotServices(edge_enabled=True)
divergence = Divergence("edge_following/following/followed_trajectory")

robot.implement_enabled = True
robot.subscribe_traj_event('zone_enter', 'work', 2., lambda: robot.move_implement('down'))
robot.subscribe_traj_event('zone_exit',  'work', 2., lambda: robot.move_implement('up'))

def loc_and_matching_ok():
  return robot.is_diagnostic_ok(path_diagnostic)

def diagnostic_callback(fsm, diagnostics):
  if not ('remote_monitoring' in diagnostics and diagnostics['remote_monitoring'].is_ok()):
    if fsm.cur_state_name != fsm.initial_state_name:
      fsm.reset(self_transit=False)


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
    self.fsm.transit("stopped")

  def update(self):
    if robot.is_diagnostic_ok(loc_diagnostic):
      self.fsm.transit("stopped")


class Idle(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.update()

  def update(self):
    matching_valid = loc_and_matching_ok()

    if divergence.get() < div_threshold_low:
      self.fsm.transit('edge')
    elif not matching_valid and robot.is_diagnostic_ok(edge_diagnostic):
      self.fsm.transit('edge')
    elif matching_valid:
      self.fsm.transit("path")


class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)

  def update(self):
    if divergence.get() < div_threshold_low:
      self.fsm.transit('edge')
    elif not loc_and_matching_ok():
      self.fsm.transit('idle')


class Edge(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(edge_steer_topic)

  def update(self):
    if not robot.is_diagnostic_ok(edge_diagnostic):
      self.fsm.transit('idle')
    elif loc_and_matching_ok() and divergence.get() > div_threshold_high:
      self.fsm.transit('path')


class ManualEdge(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(edge_steer_topic)


class ManualPath(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)


def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("path", Path())
  fsm.add_state("edge", Edge())
  fsm.add_state("manual_edge", ManualEdge())
  fsm.add_state("manual_path", ManualPath())

  #robot.set_diagnostic_callback(lambda d: diagnostic_callback(fsm, d))

  divergence.enable_fsm_info(fsm)
  fsm.start("stopped")
