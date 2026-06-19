from romea_control_switcher.core import State, JOY_BUTTON_START, Robot, Fsm
from rclpy.duration import Duration


def load(fsm: Fsm):
    """Function automatically called by the program when this statechart is loaded"""
    init_options(fsm)

    fsm.node.get_logger().info(f"{fsm.options = }")

    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("raise", Raise)
    fsm.add_state("lower", Lower)

    fsm.start("stopped")


def init_options(fsm: Fsm):
    """Configure a default value to each option if it is not defined in the YAML config file"""
    fsm.options.setdefault("loc_diagnostic", "localisation/kalman")
    fsm.options.setdefault("path_diagnostic", "path_matching")
    fsm.options.setdefault("work_exit_offset", 1.85)
    fsm.options.setdefault("work_enter_offset", -1.85)
    fsm.options.setdefault("annotation_test_length", 0.5)
    fsm.options.setdefault("raise_duration", 4.0)
    fsm.options.setdefault("lower_duration", 4.0)


def work_zone_entered(robot: Robot, fsm: Fsm):
    work_enter_offset = fsm.options["work_enter_offset"]
    annotation_test_length = fsm.options["annotation_test_length"]

    annotation = robot.get_nearest_annotation("zone_enter", "work")
    if annotation:
        dist = annotation.curvilinear_distance
        return dist < work_enter_offset and dist > work_enter_offset - annotation_test_length
    return False


def work_zone_exited(robot: Robot, fsm: Fsm):
    work_exit_offset = fsm.options["work_exit_offset"]
    annotation_test_length = fsm.options["annotation_test_length"]

    annotation = robot.get_nearest_annotation("zone_exit", "work")
    if annotation:
        dist = annotation.curvilinear_distance
        return dist < work_exit_offset and dist > work_exit_offset - annotation_test_length
    return False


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

    def update(self):
        if self.robot.is_diagnostic_ok(self.fsm.options["loc_diagnostic"]):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(self.fsm.options["path_diagnostic"])

        if work_zone_exited(self.robot, self.fsm) and self.robot.is_implement_down():
            self.fsm.transit("raise")
        elif work_zone_entered(self.robot, self.fsm) and not self.robot.is_implement_down():
            self.fsm.transit("lower")
        elif matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        if work_zone_exited(self.robot, self.fsm) and self.robot.is_implement_down():
            self.fsm.transit("raise")
        elif work_zone_entered(self.robot, self.fsm) and not self.robot.is_implement_down():
            self.fsm.transit("lower")
        elif not self.robot.is_diagnostic_ok(self.fsm.options["path_diagnostic"]):
            self.fsm.transit("idle")


class Raise(State):
    def on_entry(self):
        self.start_time = self.robot.node.get_clock().now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("up")
        self.raise_duration = Duration(seconds=self.fsm.options["raise_duration"])

    def update(self):
        cur_time = self.robot.node.get_clock().now()
        if cur_time - self.start_time > self.raise_duration:
            self.fsm.transit("idle")


class Lower(State):
    def on_entry(self):
        self.start_time = self.robot.node.get_clock().now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("down")
        self.lower_duration = Duration(seconds=self.fsm.options["lower_duration"])

    def update(self):
        cur_time = self.robot.node.get_clock().now()
        if cur_time - self.start_time > self.lower_duration:
            self.fsm.transit("idle")
