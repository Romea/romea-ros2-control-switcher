from romea_control_switcher.core import State, JOY_BUTTON_START, Robot
from rclpy.time import Duration

path_diagnostic = "path_matching"
loc_diagnostic = "localisation/robot_to_world_localisation"

uturn_offset = 2.0  # meters
raise_duration = Duration(seconds=5.0)
lower_duration = Duration(seconds=5.0)


def uturn_zone_entered(robot: Robot):
    annotation = robot.get_nearest_annotation("zone_enter", "uturn")
    return annotation and annotation.curvilinear_distance < uturn_offset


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
        # self.robot.implement_enabled = False

        self.fsm.uturn_manager.start_services()

        # self.robot.subscribe_traj_event(
        #     "zone_enter", "work", 0.0, lambda: self.robot.move_implement("down")
        # )
        # self.robot.subscribe_traj_event(
        #     "zone_exit", "work", 0.0, lambda: self.robot.move_implement("up")
        # )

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

    def update(self):
        self.fsm.uturn_manager.try_lock(self.lock_result)

    def lock_result(self, locked: bool):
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
        if annotation and annotation.curvilinear_distance < -1.0:
            self.fsm.transit("wait_others")


class WaitOthers(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.set_platoon_activated(True)

    def update(self):
        self.fsm.uturn_manager.is_all_done(self.all_uturn_done_result)

    def all_uturn_done_result(self, done: bool):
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


def load(fsm):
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
