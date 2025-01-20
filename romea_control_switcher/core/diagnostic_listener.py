from dataclasses import dataclass
from rclpy.node import Node
from rclpy.time import Time, Duration
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus


@dataclass
class Diagnostic:
    name: str
    level: int
    message: str
    values: dict

    def is_ok(self):
        return self.level == DiagnosticStatus.OK


class DiagnosticListener:
    def __init__(self, node: Node):
        self.node = node

        self.diagnostic_sub_ = self.node.create_subscription(
            DiagnosticArray, "/diagnostics", self.diagnostic_cb, qos_profile=1
        )
        self.diagnostics = {}
        self.user_cb = None
        self.previous_call_time = node.get_clock().now()
        self.minimum_call_period = Duration()

    def diagnostic_cb(self, msg: DiagnosticArray):
        for d in msg.status:
            diagnostic = Diagnostic(d.name, d.level, d.message, {})
            for pair in d.values:
                diagnostic.values[pair.key] = pair.value

            key = d.name.split(":")[0]
            self.diagnostics[key] = diagnostic

        # call the user callback if the minimum duration is ellapsed
        cur_time = Time.from_msg(msg.header.stamp) 
        cur_duration = cur_time - self.previous_call_time
        if self.user_cb and cur_duration >= self.minimum_call_period:
            self.user_cb(self.diagnostics)

        self.previous_call_time = cur_time

    def get(self, name):
        return self.diagnostics[name]

    def set_callback(self, callback, minimum_period=Duration(seconds=0.1)):
        """Set a callback that will be called when a new diagnostic is received
        @param callback a function that takes the dictionnary of diagnostics as parameter
        @param minimum_period the minimum duration between two call to the callback
        """
        self.user_cb = callback
        self.minimum_call_period = minimum_period
