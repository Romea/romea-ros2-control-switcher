import rospy
from actionlib import SimpleActionClient
import edge_following_msgs.msg
from romea_fsm_msgs.srv import FSMService


class RobotServices:
  def __init__(self, edge_enabled=False, furrow_enabled=False, innoscan_enabled=False):
    service_name = "path_following/path_following/fsm_service"
    self.path_following_service = rospy.ServiceProxy(service_name, FSMService)
    rospy.loginfo(f"wait for service: {self.path_following_service.resolved_name}")
    self.path_following_service.wait_for_service()

    if edge_enabled:
      self.edge_following_service = rospy.ServiceProxy(
          "edge_following/following/fsm_service", FSMService)
      self.edge_following_service.wait_for_service()

      self.edge_detection_action = SimpleActionClient(
          "edge_following/detection/fsm_action", edge_following_msgs.msg.EdgeDetectionAction)
      self.edge_detection_action.wait_for_server()

    if furrow_enabled:
      self.furrow_following_service = rospy.ServiceProxy(
        "furrow_following/furrow_following/fsm_service", FSMService)
      self.furrow_following_service.wait_for_service()

      self.furrow_detection_service = rospy.ServiceProxy(
        "furrow_following/detection/fsm_service", FSMService)
      self.furrow_detection_service.wait_for_service()

    rospy.loginfo("all services are ready")


  def call_path_following(self, cmd: str, arg: str = ''):
    return self.path_following_service(cmd, arg)


  def call_edge_detection(self, cmd: str, arg: str = ''):
    goal = edge_following_msgs.msg.EdgeDetectionGoal(cmd, arg)
    self.edge_detection_action.send_goal(goal)


  def call_edge_following(self, cmd: str, arg: str = ''):
    return self.edge_following_service(cmd, arg)


  def call_furrow_following(self, cmd: str, arg: str = ''):
    return self.furrow_following_service(cmd, arg)

  def call_furrow_detection(self, cmd: str, arg: str = ''):
    return self.furrow_detection_service(cmd, arg)
