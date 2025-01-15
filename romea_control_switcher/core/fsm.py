import queue
import rclpy
from typing import Type

from std_msgs.msg import Float64, String
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist

from .state import State
from .state_publisher import StatePublisher
from .robot import Robot

# external joy
# JOY_BUTTON_START = 2
# JOY_BUTTON_STOP  = 1
# JOY_BUTTON_PAUSE = 0

JOY_BUTTON_START = 2
JOY_BUTTON_STOP = 1
JOY_BUTTON_PAUSE = 3


class Fsm:
    def __init__(self, node: rclpy.node.Node, robot: Robot):
        self.node = node
        self.robot = robot
        self.states = {}
        self.initial_state_name = ""
        self.cur_state = None
        self.cur_state_name = ""
        self.joy_sub = self.node.create_subscription(
            Joy, "~/joy", self.joy_callback, qos_profile=1
        )
        self.joy_action = None
        self.joy_buttons = []
        self.cmd_steer_pub = self.node.create_publisher(
            AckermannDrive, "~/cmd_steer", qos_profile=1
        )
        self.cmd_vel_pub = self.node.create_publisher(Twist, "~/cmd_vel", qos_profile=1)
        self.cmd_steer_sub = None
        self.cmd_vel_sub = None
        self.previous_pause_button_state = 0
        self.linear_speed_enabled = True
        self.external_speed = 0.0
        self.max_speed = 1000.0
        self.marker_msg = ""
        self.state_publisher = StatePublisher(self.node)
        self.transition_queue = queue.Queue()
        self.transition_queue_locked = False
        self.transition_sub = self.node.create_subscription(
            String, "~/transition", self.transition_callback, qos_profile=1
        )
        self.cmd_sub = self.node.create_subscription(
            String, "~/cmd", self.cmd_callback, qos_profile=1
        )
        self.update_timer = self.node.create_timer(0.05, self.update)

        self.node.declare_parameter("~/use_external_linear_speed", False)
        param = self.node.get_parameter("~/use_external_linear_speed")
        self.use_external_speed = param.get_parameter_value().bool_value
        if self.use_external_speed:
            self.external_speed_sub = self.node.create_subscription(
                Float64,
                "~/external_linear_speed",
                self.external_speed_callback,
                qos_profile=1,
            )

        self.emergency_steer_sub = self.node.create_subscription(
            AckermannDrive,
            "~/emergency_cmd_steer",
            self.emergency_steer_callback,
            qos_profile=1,
        )

    def add_state(self, name: str, state_class: Type[State]):
        """Add a state to the finite state machine.
        The state machine can switch on it using the transit() method.
        """

        self.node.get_logger().info(f"adding state: {name}")
        new_state = state_class(name, self.robot, self)
        self.states[name] = new_state
        new_state.on_init()

    def start(self, initial_state_name):
        """Start the state machine using the specified initial state"""

        self.node.get_logger().info("starting state machine")
        self.node.get_logger().info(f"initial state: {initial_state_name}")

        self.initial_state_name = initial_state_name
        self.cur_state = self.states[initial_state_name]
        self.cur_state_name = initial_state_name
        self.cur_state.on_entry()

        self.state_publisher.publish(initial_state_name)

    def transit(self, state_name):
        """Change the current state.
        During the transition, the onExit() method is called on the previous state and
        the onEntry() is called on the new state.
        There is no destruction or creation of state instances.
        If this function is called by onEntry(), the next transition is queued.
        """
        self.transition_queue.put_nowait(state_name)

        if not self.transition_queue_locked:
            self.transition_queue_locked = True
            while not self.transition_queue.empty():
                next_state_name = self.transition_queue.get_nowait()
                self.handle_one_transition(next_state_name)
            self.transition_queue_locked = False

    def handle_one_transition(self, state_name):
        """Implementation of the transition function
        This function is called by transit() for each enqueued transition
        """
        if self.cur_state:
            self.joy_action = None
            self.cur_state.on_exit()

        if state_name in self.states:
            self.cur_state = self.states[state_name]
            self.cur_state_name = state_name
            self.cur_state.on_entry()

            self.state_publisher.publish(state_name)
            self.node.get_logger().info(f"switching to state: {state_name}")

        else:
            self.node.get_logger().warn(
                f"Failed to transition to '{state_name}': unknown state"
            )

    def joy_callback(self, msg):
        """This method is called when a message is received on the '~joy' topic
        It executes the currently configured joy_action.
        It also allows to toggle the cmd_steer publication depending of the state of
        a button configured using JOY_BUTTON_PAUSE variable
        """

        self.joy_buttons = msg.buttons

        if msg.buttons[JOY_BUTTON_STOP]:
            self.previous_pause_button_state = False
            self.reset()

        else:
            pause_button_state = msg.buttons[JOY_BUTTON_PAUSE]
            if pause_button_state and not self.previous_pause_button_state:
                self.linear_speed_enabled = not self.linear_speed_enabled

            self.previous_pause_button_state = pause_button_state

            if self.joy_action:
                self.joy_action(msg)

    def set_cmd_steer_sub(self, topic_name):
        """configure the currently listened cmd_steer topic
        The FSM handles subscribing to the given topic name
        :param topic_name: the name of the topic.
            The topic must be of ackermann_msgs/AckermannDrive type
            The 'None' value is accepted to disable subscribing
        """

        if self.cmd_steer_sub:
            self.cmd_steer_sub.unregister()

        if topic_name:
            self.cmd_steer_sub = self.node.create_subscription(
                AckermannDrive, topic_name, self.cmd_steer_callback
            )
        else:
            self.cmd_steer_sub = None

    def set_cmd_vel_sub(self, topic_name):
        """configure the currently listened cmd_vel topic
        The FSM handles subscribing to the given topic name
        :param topic_name: the name of the topic.
            The topic must be of ackermann_msgs/AckermannDrive type
            The 'None' value is accepted to disable subscribing
        """

        if self.cmd_vel_sub:
            self.cmd_vel_sub.unregister()

        if topic_name:
            self.cmd_vel_sub = self.node.create_subscription(
                Twist, topic_name, self.cmd_vel_callback
            )
        else:
            self.cmd_vel_sub = None

    def cmd_steer_callback(self, msg: AckermannDrive):
        """Callback called by a cmd_steer subscriber.
        The subscriber can be configured by the set_cmd_steer_sub() method.
        The linear speed of the subscriber message can be altered to enable/disable the movement
        of the robot or can be controlled by another topic.
        """
        if self.use_external_speed:
            msg.speed = self.external_speed

        if not self.linear_speed_enabled:
            msg.speed = 0

        self.cmd_steer_pub.publish(msg)

    def cmd_vel_callback(self, msg: Twist):
        """Callback called by a cmd_vel subscriber.
        The subscriber can be configured by the set_cmd_vel_sub() method.
        The linear speed of the subscriber message can be altered to enable/disable the movement
        of the robot or can be controlled by another topic.
        """
        if self.use_external_speed:
            msg.linear.x = self.external_speed

        if not self.linear_speed_enabled:
            msg.linear.x = 0

        if msg.linear.x > self.max_speed:
            msg.linear.x = self.max_speed
        if msg.linear.x < -self.max_speed:
            msg.linear.x = -self.max_speed

        self.cmd_vel_pub.publish(msg)

    def send_stop_cmd(self):
        """Send a stop command on the ~cmd_steer topic."""

        # default command has all its parameters set to 0
        cmd = AckermannDrive()
        self.cmd_steer_pub.publish(cmd)
        cmd = Twist()
        self.cmd_vel_pub.publish(cmd)

    def external_speed_callback(self, msg: Float64):
        """Callback called by a ~external_linear_speed publisher
        This callback is enabled only if ~use_external_linear_speed is true.
        """
        self.external_speed = msg.data

    def set_info(self, info: str):
        """Set a message that will be shown in rviz"""
        self.state_publisher.info = info

    def transition_callback(self, msg: String):
        """Callback called to manually apply a transition"""
        state_name = msg.data
        self.transit(state_name)

    def cmd_callback(self, msg: String):
        """Called when a cmd is sent"""
        self.node.get_logger().info(f"Command received: {msg.data}")

        if msg.data == "pause":
            self.linear_speed_enabled = not self.linear_speed_enabled
            return

        mj = Joy()
        mj.buttons = [0] * 10

        if msg.data == "start":
            mj.buttons[JOY_BUTTON_START] = 1
        elif msg.data == "stop":
            mj.buttons[JOY_BUTTON_STOP] = 1

        self.joy_callback(mj)

    def update(self, data=None):
        """Call update() method of the current state
        By default, this function is never called but it is possible to call it regularly
        to handle some data and decide to make a transition to another state
        """
        if self.cur_state:
            self.cur_state.update()

    def emergency_steer_callback(self, msg: AckermannDrive):
        """Callback called when there is a message on the emergency_steer topic
        The state machine is then forced to stop.
        """
        self.set_cmd_steer_sub(None)
        self.cmd_steer_pub.publish(msg)
        self.transit(self.initial_state_name)

        if self.joy_action:
            mj = Joy()
            mj.buttons = [0] * 10
            mj.buttons[JOY_BUTTON_STOP] = 1
            self.joy_action(mj)

    def is_button_pressed(self, button_id):
        """return True if the corresponding button is pressed"""
        return button_id < len(self.joy_buttons) and self.joy_buttons[button_id]

    def reset(self, self_transit=True):
        """transit to the initial state"""
        if self_transit or self.cur_state_name != self.initial_state_name:
            self.transit(self.initial_state_name)
