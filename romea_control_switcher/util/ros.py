from rcl_interfaces.msg import ParameterValue
from rclpy.node import Node
from rclpy.parameter import Parameter

def get_param(node: Node, name: str, default=None) -> ParameterValue:
    if default:
        default_param = Parameter(name, value=default)
        return node.get_parameter_or(name, default_param).get_parameter_value()
    return node.get_parameter(name).get_parameter_value()
