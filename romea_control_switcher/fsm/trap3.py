import rospy
from std_srvs.srv import SetBool
from std_msgs.msg import Float64

from romea_control_switcher.core import Robot, JOY_BUTTON_START, RobotServices, State


trap_duration = 3.0   # durée d'attente en secondes pour mettre les piéges

path_steer_topic = "path_following/path_following/cmd_steer"
path_diagnostic  = 'path_following/path_matching'
loc_diagnostic   = 'localisation/robot_localisation'
robot = Robot()
services = RobotServices()

trap_is_set = [False]   # initialement, le piége n'est pas activé


def disable_trap_is_set():
  trap_is_set[0] = False
  
robot.subscribe_traj_event('zone_exit', 'Trap', -0.1, disable_trap_is_set)  
  
def trapping_zone_entered():
  annotation = robot.get_nearest_annotation('zone_enter', 'Trap')
  return not trap_is_set[0] and annotation and annotation.curvilinear_distance < 0.2
  

def loc_and_matching_ok():
  return robot.is_diagnostic_ok(path_diagnostic) and robot.is_diagnostic_ok(loc_diagnostic)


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
      self.fsm.transit("path")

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

    if trapping_zone_entered():
      self.fsm.transit("trap")
    elif matching_valid:
      self.fsm.transit("path")


class Trap(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(None)
    self.fsm.send_stop_cmd()
    self.start_time = rospy.Time.now()
    trap_is_set[0] = True
    print("trigger new trap")

  def update(self):
    time = rospy.Time.now()
    if (time - self.start_time).to_sec() > trap_duration:
      self.fsm.transit("idle")
    

class Path(State):
  def on_entry(self):
    self.fsm.set_cmd_steer_sub(path_steer_topic)

  def update(self):
    if trapping_zone_entered():
      self.fsm.transit('trap')
    elif not robot.is_diagnostic_ok(path_diagnostic):
      self.fsm.transit('idle')


def load(fsm):
  fsm.add_state("stopped", Stopped())
  fsm.add_state("initialization", Initialization())
  fsm.add_state("idle", Idle())
  fsm.add_state("trap", Trap())
  fsm.add_state("path", Path())

  # robot.subscribe_traj_event('zone_enter', 'trap', 0.2, lambda: fsm.transit('trap'))

  fsm.start("stopped")
