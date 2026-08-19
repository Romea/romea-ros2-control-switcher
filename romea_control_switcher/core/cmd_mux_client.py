import rclpy
from rclpy.node import Node
from romea_cmd_mux_msgs.srv import Subscribe, Unsubscribe

SERVICE_TIMEOUT = 7.0
SERVICE_CALL_TIMEOUT = 3.0


def resolve_topic_name(node: Node, topic: str) -> str:
    """Get absolute path of the topic"""
    if topic.startswith("/"):
        return topic
    if topic.startswith("~/"):
        return f"{node.get_namespace()}/{node.get_name()}/{topic[2:]}"
    return f"{node.get_namespace()}/{topic}"


def subscribe(node: Node, topic: str, priority: int, timeout: float) -> bool:
    client = node.create_client(Subscribe, "base/cmd_mux/subscribe")
    node.get_logger().info("waiting for cmd_mux subscription service...")
    service_ready = client.wait_for_service(SERVICE_TIMEOUT)
    if not service_ready:
        node.get_logger().error("cmd_mux service not available (timeout)")
        return False

    request = Subscribe.Request()
    request.topic = resolve_topic_name(node, topic)
    request.priority = priority
    request.timeout = timeout

    node.get_logger().debug("call cmd_mux subscription service")
    node.get_logger().debug(f"request: {request}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=SERVICE_CALL_TIMEOUT)
    result = future.result()

    if result is None:
        node.get_logger().error("cmd_mux service call timeout")
        return False

    node.get_logger().debug(f"result: {result}")

    if result.result == result.ACCEPTED:
        node.get_logger().info(f"cmd_mux: subscription for '{topic}' has been accepted")
        return True
    elif result.result == result.REJECTED_TOPIC_ALREADY_SUBSCRIBED:
        node.get_logger().warning(f"cmd_mux: subscription rejected for '{topic}': already subscribed")
    elif result.result == result.REJECTED_PRIORITY_ALREADY_USED:
        node.get_logger().error(
            f"cmd_mux: subscription rejected for '{topic}': priority already used"
        )
    else:
        node.get_logger().error("cmd_mux: unknown result code")

    return False


def unsubscribe(node: Node, topic: str):
    client = node.create_client(Unsubscribe, "base/cmd_mux/unsubscribe")
    node.get_logger().info("waiting for cmd_mux unsubscription service...")
    service_ready = client.wait_for_service(SERVICE_TIMEOUT)
    if not service_ready:
        node.get_logger().error("cmd_mux service not available (timeout)")
        return False

    request = Unsubscribe.Request()
    request.topic = resolve_topic_name(node, topic)

    node.get_logger().debug("call cmd_mux unsubscription service")
    node.get_logger().debug(f"request: {request}")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    result = future.result()

    if result is None:
        node.get_logger().error("cmd_mux service call timeout")
        return False

    node.get_logger().debug(f"result: {result}")

    if result.result == result.ACCEPTED:
        node.get_logger().info(f"cmd_mux: unsubscription for '{topic}' has been accepted")
        return True
    elif result.result == result.REJECTED:
        node.get_logger().error(
            f"cmd_mux: unsubscription rejected for '{topic}': already subscribed"
        )
    else:
        node.get_logger().error("cmd_mux: unknown result code")

    return False
