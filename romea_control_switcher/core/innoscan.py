import rclpy
from romea_innoscan_msgs.srv import Scan, Empty, GetFloat, SetFloat
from romea_innoscan_msgs.msg import Event


class InnoScan:
  def __init__(self, node_path: str = "innoscan"):
    self.scan_ended = False

    self.services = {
      'scan': rospy.ServiceProxy("innoscan/scan", Scan),
      'move_home': rospy.ServiceProxy("innoscan/move_home", Empty),
      'set_origin': rospy.ServiceProxy("innoscan/set_origin", SetFloat),
      'set_speed': rospy.ServiceProxy("innoscan/set_speed", SetFloat),
      'get_speed': rospy.ServiceProxy("innoscan/get_speed", GetFloat),
      'move_to': rospy.ServiceProxy("innoscan/move_to", SetFloat),
      'move_by': rospy.ServiceProxy("innoscan/move_by", SetFloat),
      'get_position': rospy.ServiceProxy("innoscan/get_position", GetFloat),
    }
    self.scan_event_sub = rospy.Subscriber("innoscan/scan_ended", Event, self. scan_event_cb_)

    for srv in self.services.values():
      rospy.loginfo(f" - waiting for service: {srv.resolved_name}")
      srv.wait_for_service()

    rospy.loginfo("All innoscan services are ready.")

  def call_service(self, name: str, *args):
    try:
      res = self.services[name](*args)
      if not res.success:
        rospy.logwarn(f"innoscan service '{name}' failed: {res.message}")
    except rospy.ServiceException as e:
      rospy.logerr(f"innoscan service '{name}' exception: {e}")
      return None
    return res

  def start_scan(self, angle_begin, angle_end):
    self.scan_ended = False
    res = self.call_service('scan', angle_begin, angle_end)
    return res and res.success

  def scan_event_cb_(self, msg: Event):
    if msg.event == 'Ended':
      self.scan_ended = True
    else:
      rospy.logwarn(f"Unknown innoscan event received: '{msg.event}'")

  def check_scan_ended(self):
    return self.scan_ended

  def move_home(self):
    res = self.call_service("move_home")
    return res and res.success

  def move_to(self, angle: float):
    res = self.call_service("move_to", angle)
    return res and res.success

  def move_by(self, angle: float):
    res = self.call_service("move_by", angle)
    return res and res.success

  def get_position(self):
    res = self.call_service("get_position")
    if not res:
      return None
    return res.value

  def get_speed(self):
    res = self.call_service("get_speed")
    if not res:
      return None
    return res.value

  def set_speed(self, speed: float):
    res = self.call_service("set_speed", speed)
    return res and res.success

  def set_origin(self, angle: float):
    res = self.call_service("set_origin", angle)
    return res and res.success
