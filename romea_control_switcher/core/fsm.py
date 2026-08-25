import math
import queue
from rclpy.node import Node
from rclpy.parameter import Parameter
from typing import Mapping, Type

from std_msgs.msg import String
from sensor_msgs.msg import Joy

from .state import State
from .state_publisher import StatePublisher
from .robot import Robot
from .uturn_manager import UturnManager
from .divergence import Divergence

import sys

# external joy
# JOY_BUTTON_START = 2
# JOY_BUTTON_STOP  = 1
# JOY_BUTTON_CANCEL = 0

JOY_BUTTON_START = 2
JOY_BUTTON_STOP = 1
JOY_BUTTON_CANCEL = 3


class Fsm:
    def __init__(self, node: Node, robot: Robot):
        self.node = node
        self.robot = robot
        self.uturn_manager = None
        self.states = {}
        self.initial_state_name = ""
        self.cur_state = None
        self.cur_state_name = ""
        self.divergence = None

        # self.options = self.node.get_parameters_by_prefix("statechart_options")
        # print(f"{self.options = }", file=sys.stderr)

        params = self.node.get_parameters_by_prefix("statechart_options")
        self.options = {k: v.value for k, v in params.items()}

        self.joy_sub = self.node.create_subscription(
            Joy, "joystick/joy", self.joy_callback_, qos_profile=1
        )
        self.joy_action = None
        self.joy_buttons = []
        self.previous_pause_button_state = 0
        self.linear_speed_enabled = True
        self.marker_msg = ""
        self.state_publisher = StatePublisher(self.node, self.robot.robot_prefix)
        self.transition_queue = queue.Queue()
        self.transition_queue_locked = False
        self.transition_sub = self.node.create_subscription(
            String, "~/transition", self.transition_callback_, qos_profile=1
        )
        self.cmd_sub = self.node.create_subscription(
            String, "~/cmd", self.cmd_callback_, qos_profile=1
        )
        self.update_timer = self.node.create_timer(0.05, self.update)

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
            self.node.get_logger().warn(f"Failed to transition to '{state_name}': unknown state")

    def joy_callback_(self, msg):
        """This method is called when a message is received on the '~joy' topic
        It executes the currently configured joy_action.
        It also allows to toggle the cmd_steer publication depending of the state of
        a button configured using JOY_BUTTON_PAUSE variable
        """

        self.joy_buttons = msg.buttons

        if msg.buttons[JOY_BUTTON_STOP]:
            self.reset()

        else:
            cancel_button_state = msg.buttons[JOY_BUTTON_CANCEL]
            if cancel_button_state and not self.previous_cancel_button_state:
                if self.uturn_manager:
                    self.uturn_manager.unlock()

            self.previous_cancel_button_state = cancel_button_state

            if self.joy_action:
                self.joy_action(msg)

    def set_info(self, info: str):
        """Set a message that will be shown in rviz"""
        self.state_publisher.info = info

    def transition_callback_(self, msg: String):
        """Callback called to manually apply a transition"""
        state_name = msg.data
        self.transit(state_name)

    def cmd_callback_(self, msg: String):
        """Called when a cmd is sent"""
        self.node.get_logger().info(f"Command received: {msg.data}")
        self.send_command(msg)

    def update(self, data=None):
        """Call update() method of the current state
        By default, this function is never called but it is possible to call it regularly
        to handle some data and decide to make a transition to another state
        """
        if self.cur_state:
            self.cur_state.update()

    def is_button_pressed(self, button_id):
        """return True if the corresponding button is pressed"""
        return button_id < len(self.joy_buttons) and self.joy_buttons[button_id]

    def reset(self, self_transit=True):
        """transit to the initial state"""
        if self_transit or self.cur_state_name != self.initial_state_name:
            self.transit(self.initial_state_name)

    def send_command(self, cmd: str):
        mj = Joy()
        mj.buttons = [0] * 10

        if cmd == "start":
            mj.buttons[JOY_BUTTON_START] = 1
        elif cmd == "stop":
            mj.buttons[JOY_BUTTON_STOP] = 1

        self.node.get_logger().info(f"fsm: send command: {cmd}")
        self.joy_callback_(mj)

    def create_divergence(self, topic: str):
        self.divergence = Divergence(self.node, topic)

        def info_callback(div: float):
            if math.isnan(div):
                info = "div: failed"
            else:
                info = f"div: {div:.4}"

            self.set_info(info)

        self.divergence.set_callback(info_callback)

    def load_uturn_manager(self):
        self.uturn_manager = UturnManager(self.node)
        self.uturn_manager.start_services()
