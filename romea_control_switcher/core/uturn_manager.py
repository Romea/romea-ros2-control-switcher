import rclpy
from std_srvs.srv import SetBool


class UturnManager:
    def __init__(self, node: rclpy.node.Node):
        self.node = node

    def start_services(self):
        self.lock_srv = self.node.create_client(SetBool, "/uturn_manager/lock")
        self.done_srv = self.node.create_client(SetBool, "/uturn_manager/uturn_done")

        self.node.get_logger().info("uturn_manager: wait for lock service...")
        if not self.lock_srv.wait_for_service(5.0):
            self.node.get_logger().error("uturn_manager: lock service timeout")

        self.node.get_logger().info("uturn_manager: wait for uturn_done service...")
        if not self.done_srv.wait_for_service(5.0):
            self.node.get_logger().error("uturn_manager: uturn_done service timeout")

    def try_lock(self, result_callback=None):
        self._call_lock(True, result_callback)

    def unlock(self, result_callback=None):
        self.node.get_logger().info("uturn: unlock")
        self._call_lock(False, result_callback)

    def _call_lock(self, value: bool, result_callback):
        """ call lock service and execute result_callback(result) when the service is answered """
        request = SetBool.Request(data=value)
        future = self.lock_srv.call_async(request)
        if result_callback is not None:
            future.add_done_callback(lambda f: result_callback(f.result().success))

    def is_all_done(self, result_callback):
        self.node.get_logger().info("uturn: request uturn_done")
        request = SetBool.Request()
        future = self.lock_srv.call_async(request)
        if result_callback is not None:
            future.add_done_callback(lambda f: result_callback(f.result().success))
