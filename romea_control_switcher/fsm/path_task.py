from romea_control_switcher.core import State, JOY_BUTTON_START, Robot, Fsm
from rclpy.time import Duration

path_diagnostic = "path_matching"
loc_diagnostic = "localisation/robot_to_world_localisation"

work_exit_offset = 1.35
work_enter_offset = -1.35
annotation_test_length = 0.5
raise_duration = Duration(seconds=4.0)
lower_duration = Duration(seconds=4.0)


def load(fsm: Fsm):
    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("raise", Raise)
    fsm.add_state("lower", Lower)

    fsm.start("stopped")


def work_zone_entered(robot: Robot):
    annotation = robot.get_nearest_annotation("zone_enter", "work")
    if annotation:
        dist = annotation.curvilinear_distance
        return dist < work_enter_offset and dist > work_enter_offset - annotation_test_length
    return False


def work_zone_exited(robot: Robot):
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
        if self.robot.is_diagnostic_ok(loc_diagnostic):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)

        if work_zone_exited(self.robot) and self.robot.is_implement_down():
            self.fsm.transit("raise")
        elif work_zone_entered(self.robot) and not self.robot.is_implement_down():
            self.fsm.transit("lower")
        elif matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        if work_zone_exited(self.robot) and self.robot.is_implement_down():
            self.fsm.transit("raise")
        elif work_zone_entered(self.robot) and not self.robot.is_implement_down():
            self.fsm.transit("lower")
        elif not self.robot.is_diagnostic_ok(path_diagnostic):
            self.fsm.transit("idle")


class Raise(State):
    def on_entry(self):
        self.start_time = self.robot.node.get_clock().now()
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()
        self.robot.move_implement("up")

    def update(self):
        cur_time = self.robot.node.get_clock().now()
        if cur_time - self.start_time > raise_duration:
            self.fsm.transit("idle")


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
