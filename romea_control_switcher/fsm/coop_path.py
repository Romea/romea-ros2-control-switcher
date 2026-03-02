from romea_control_switcher.core import State, JOY_BUTTON_START, Robot, Fsm
from rclpy.time import Duration

path_diagnostic = "path_matching"
loc_diagnostic = "localisation/robot_to_world_localisation"

robot_length = 3.2  # used to stop the robot before the uturn area
implement_length = 1.0  # used to stop the robot after the beginning of the work area
raise_duration = Duration(seconds=4.0)
lower_duration = Duration(seconds=4.0)


def load(fsm: Fsm):
    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("wait_uturn", WaitUturn)
    fsm.add_state("uturn", Uturn)
    fsm.add_state("wait_others", WaitOthers)
    fsm.add_state("raise", Raise)
    fsm.add_state("lower", Lower)

    fsm.start("stopped")


def uturn_zone_entered(robot: Robot):
    # use zone_exit:work instead of uturn (for loop demo)
    annotation = robot.get_nearest_annotation("zone_exit", "work")
    return annotation and annotation.curvilinear_distance < robot_length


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
        self.robot.implement_enabled = True
        self.fsm.create_uturn_manager()
        self.fsm.uturn_manager.start_services()

    def update(self):
        if self.robot.is_diagnostic_ok(loc_diagnostic):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.set_platoon_activated(True)
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)

        if uturn_zone_entered(self.robot):
            self.fsm.transit("wait_uturn")
        elif matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        if uturn_zone_entered(self.robot):
            self.fsm.transit("raise")
        elif not self.robot.is_diagnostic_ok(path_diagnostic):
            self.fsm.transit("idle")


class WaitUturn(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.set_platoon_activated(False)
        self.fsm.uturn_manager.try_lock(self.lock_result)

    def on_exit(self):
        self.fsm.uturn_manager.cancel_lock()

    def lock_result(self, locked: bool):
        self.robot.node.get_logger().info("lock result")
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
        if annotation and annotation.curvilinear_distance < -implement_length:
            self.fsm.transit("wait_others")


class WaitOthers(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.fsm.uturn_manager.is_all_done(self.all_uturn_done_result)
        self.robot.set_platoon_activated(True)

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
