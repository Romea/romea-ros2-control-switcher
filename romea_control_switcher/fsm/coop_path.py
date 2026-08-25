from romea_control_switcher.core import State, JOY_BUTTON_START, Robot, Fsm
from rclpy.duration import Duration

# robot_length = 3.2  # used to stop the robot before the uturn area
# implement_length = 1.0  # used to stop the robot after the beginning of the work area
# raise_duration = Duration(seconds=4.0)
# lower_duration = Duration(seconds=4.0)


def load(fsm: Fsm):
    """Function automatically called by the program when this statechart is loaded"""
    init_options(fsm)
    fsm.add_state("error", Error)
    fsm.add_state("stopped", Stopped)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("wait_uturn", WaitUturn)
    fsm.add_state("uturn", Uturn)
    fsm.add_state("wait_others", WaitOthers)
    fsm.add_state("raise", Raise)
    fsm.add_state("lower", Lower)

    fsm.load_uturn_manager()

    fsm.start("stopped")


def init_options(fsm: Fsm):
    """Configure a default value to each option if it is not defined in the YAML config file"""
    fsm.options.setdefault("path_diagnostic", "path_matching")
    fsm.options.setdefault("work_exit_offset", 1.85)
    fsm.options.setdefault("work_enter_offset", -1.85)
    fsm.options.setdefault("annotation_test_length", 0.5)
    fsm.options.setdefault("raise_duration", 4.0)
    fsm.options.setdefault("lower_duration", 4.0)


def uturn_zone_exited(robot: Robot, fsm: Fsm):
    work_enter_offset = fsm.options["work_enter_offset"]
    annotation_test_length = fsm.options["annotation_test_length"]

    annotation = robot.get_nearest_annotation("zone_enter", "work")
    if annotation:
        dist = annotation.curvilinear_distance
        return dist < work_enter_offset and dist > work_enter_offset - annotation_test_length
    return False


def uturn_zone_entered(robot: Robot, fsm: Fsm):
    # use zone_exit:work instead of uturn (for loop demo)
    work_exit_offset = fsm.options["work_exit_offset"]
    annotation_test_length = fsm.options["annotation_test_length"]

    annotation = robot.get_nearest_annotation("zone_enter", "uturn")
    if annotation:
        dist = annotation.curvilinear_distance
        return dist < work_exit_offset and dist > work_exit_offset - annotation_test_length
    return False


# this state do nothing
class Error(State):
    pass


class Stopped(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()

        if not self.robot.implement_enabled:
            self.fsm.node.get_logger().error("the implement must be enabled")
            self.fsm.transit("error")

    def update(self):
        if self.fsm.is_button_pressed(JOY_BUTTON_START):
            self.fsm.transit("idle")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.set_platoon_activated(True)
        self.update()

    def update(self):
        if uturn_zone_entered(self.robot, self.fsm):
            if self.robot.is_implement_down():
                self.fsm.transit("raise")
            else:
                self.fsm.transit("wait_uturn")
        elif self.robot.is_diagnostic_ok(self.fsm.options["path_diagnostic"]):
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        if uturn_zone_entered(self.robot, self.fsm):
            if self.robot.is_implement_down():
                self.fsm.transit("raise")
            else:
                self.fsm.transit("wait_uturn")
        elif not self.robot.is_diagnostic_ok(self.fsm.options["path_diagnostic"]):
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
        if uturn_zone_exited(self.robot, self.fsm):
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
        if done:
            self.fsm.transit("lower")


class Raise(State):
    def on_init(self):
        self.raise_duration = Duration(seconds=self.fsm.options["raise_duration"])
        self.clock = self.robot.node.get_clock()

    def on_entry(self):
        self.start_time = self.clock.now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("up")

    def update(self):
        if self.clock.now() - self.start_time > self.raise_duration:
            self.fsm.transit("wait_uturn")


class Lower(State):
    def on_init(self):
        self.lower_duration = Duration(seconds=self.fsm.options["lower_duration"])
        self.clock = self.robot.node.get_clock()

    def on_entry(self):
        self.start_time = self.clock.now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("down")

    def update(self):
        if self.clock.now() - self.start_time > self.lower_duration:
            self.fsm.transit("idle")
