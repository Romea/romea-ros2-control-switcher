import rclpy
from romea_path_msgs.action import Lock, UturnDone
from rclpy.action import ActionClient


class UturnManager:
    def __init__(self, node: rclpy.node.Node):
        self.node = node
        self.lock_ongoing = False
        self.all_done_goal_handle: rclpy.action.client.ClientGoalHandle = None
        self.lock_goal_handle: rclpy.action.client.ClientGoalHandle = None

    def start_services(self):
        # self.lock_srv = self.node.create_client(SetBool, "")
        # self.done_srv = self.node.create_client(SetBool,)
        self.lock_action = ActionClient(self.node, Lock, "/uturn_manager/lock")
        self.done_action = ActionClient(self.node, UturnDone, "/uturn_manager/uturn_done")

        self.node.get_logger().info("uturn_manager: wait for lock action...")
        if not self.lock_action.wait_for_server(5.0):
            self.node.get_logger().error("uturn_manager: lock action timeout")

        self.node.get_logger().info("uturn_manager: wait for uturn_done action...")
        if not self.done_action.wait_for_server(5.0):
            self.node.get_logger().error("uturn_manager: uturn_done action timeout")

    def try_lock(self, result_callback=None):
        self._call_lock(True, result_callback)

    def unlock(self, result_callback=None):
        self.node.get_logger().info("uturn: unlock")
        self._call_lock(False, result_callback)

    def _call_lock(self, value: bool, result_callback):
        """ call lock service and execute result_callback(result) when the service is answered """
        goal = Lock.Goal(data=value)
        future = self.lock_action.send_goal_async(goal)
        future.add_done_callback(lambda f: self.lock_goal_callback(future, result_callback))

    def lock_goal_callback(self, future, result_callback):
        self.lock_goal_handle = future.result()
        if not self.lock_goal_handle.accepted:
            self.node.get_logger().info('Goal rejected ')
            return

        result_future = self.lock_goal_handle.get_result_async()
        if result_callback is not None:
            result_future.add_done_callback(lambda f: result_callback(True))

    def cancel_lock(self):
        if self.lock_goal_handle is not None:
            self.lock_goal_handle.cancel_goal_async()
    
    def is_all_done(self, result_callback):
        goal = UturnDone.Goal()
        future = self.done_action.send_goal_async(goal)
        future.add_done_callback(lambda f: self.all_done_goal_callback(future, result_callback))

    def all_done_goal_callback(self, future, result_callback):
        self.all_done_goal_handle = future.result()
        if not self.all_done_goal_handle.accepted:
            self.node.get_logger().info('Goal rejected ')
            return

        result_future = self.all_done_goal_handle.get_result_async()
        if result_callback is not None:
            result_future.add_done_callback(lambda f: result_callback(True))

    def cancel_is_all_done(self):
        if self.all_done_goal_handle is not None:
            self.all_done_goal_handle.cancel_goal_async()
