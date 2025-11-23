from romea_control_switcher.core import State, JOY_BUTTON_START, Robot, Fsm
from rclpy.time import Duration

edge_diagnostic = "edge_following"
path_diagnostic = "path_matching"
loc_diagnostic = "localisation/robot_to_world_localisation"
edge_trajectory_topic = "edge_following/followed_trajectory"

uturn_enter_offset = 2.0  # meters
uturn_exit_offset = -2.0  # meters
raise_duration = Duration(seconds=5.0)
lower_duration = Duration(seconds=5.0)

div_threshold_low = 0.3
div_threshold_high = 0.6

work_speed = 1.0


def load(fsm: Fsm):
    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("edge", Edge)
    fsm.add_state("wait_uturn", WaitUturn)
    fsm.add_state("uturn", Uturn)
    fsm.add_state("wait_others", WaitOthers)
    fsm.add_state("raise", Raise)
    fsm.add_state("lower", Lower)

    fsm.start("stopped")


def uturn_zone_entered(robot: Robot):
    annotation = robot.get_nearest_annotation("zone_enter", "uturn")
    return annotation and annotation.curvilinear_distance < uturn_enter_offset


class Stopped(State):
    def on_init(self):
        self.initialized = False

    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()

        if not self.initialized:
            self.initialized = True
            self.fsm.transit("initialization")

    def update(self):
        if self.fsm.is_button_pressed(JOY_BUTTON_START):
            self.fsm.transit("idle")


class Initialization(State):
    def on_entry(self):
        self.fsm.node.get_logger().info("initialize robot implement + platoon")
        self.robot.implement_enabled = True
        self.robot.set_platoon_activated(True)

        self.fsm.node.get_logger().info("create divergence client")
        self.fsm.create_divergence(edge_trajectory_topic)

        self.fsm.node.get_logger().info("create uturn client")
        self.fsm.create_uturn_manager()
        self.fsm.uturn_manager.start_services()

    def update(self):
        if self.robot.is_diagnostic_ok(loc_diagnostic):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        # self.robot.set_platoon_activated(True)
        self.robot.command.use_external_speed = True
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)

        if uturn_zone_entered(self.robot):
            self.fsm.transit("wait_uturn")
        elif edge_valid and matching_valid and self.fsm.divergence.get() < div_threshold_low:
            self.fsm.transit("edge")
        elif matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)

        if uturn_zone_entered(self.robot):
            self.fsm.transit("raise")
        elif edge_valid and matching_valid and self.fsm.divergence.get() < div_threshold_low:
            self.fsm.transit("edge")
        elif not matching_valid:
            self.fsm.transit("idle")


class Edge(State):
    def on_entry(self):
        self.robot.command.subscribe("edge_following")

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)

        if uturn_zone_entered(self.robot):
            self.fsm.transit("raise")
        elif not edge_valid:
            self.fsm.transit("idle")
        elif matching_valid and self.fsm.divergence.get() > div_threshold_high:
            self.fsm.transit("path")


class WaitUturn(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.command.use_external_speed = False
        self.fsm.uturn_manager.try_lock(self.lock_result)

    def on_exit(self):
        self.fsm.uturn_manager.cancel_lock()

    def lock_result(self, locked: bool):
        self.robot.node.get_logger().info(f"uturn is locked?: {locked}")
        if locked:
            self.fsm.transit("uturn")


class Uturn(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def on_exit(self):
        self.fsm.uturn_manager.unlock()

    def update(self):
        # for a in self.robot.annotations:
        #     self.robot.node.get_logger().info(f"{self.robot.annotations}")
        annotation = self.robot.get_nearest_annotation("zone_exit", "uturn")
        if annotation and annotation.curvilinear_distance < uturn_exit_offset:
            self.fsm.transit("wait_others")


class WaitOthers(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.fsm.uturn_manager.is_all_done(self.all_uturn_done_result)
        # self.robot.set_platoon_activated(True)
        self.robot.command.use_external_speed = True

    def on_exit(self):
        self.fsm.uturn_manager.cancel_is_all_done()

    def all_uturn_done_result(self, done: bool):
        self.robot.node.get_logger().info("all uturn done result")
        if done:
            self.fsm.transit("lower")


class Raise(State):
    def on_entry(self):
        self.start_time = self.robot.node.get_clock().now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("up")

    def update(self):
        cur_time = self.robot.node.get_clock().now()
        if cur_time - self.start_time > raise_duration:
            self.fsm.transit("wait_uturn")


class Lower(State):
    def on_entry(self):
        self.start_time = self.robot.node.get_clock().now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("down")

    def update(self):
        cur_time = self.robot.node.get_clock().now()
        if cur_time - self.start_time > lower_duration:
            self.fsm.transit("idle")
