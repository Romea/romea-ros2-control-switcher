from romea_control_switcher.core import State, JOY_BUTTON_START, Fsm
# from romea_control_switcher.core import RobotServices

path_diagnostic = "path_following/path_matching"
loc_diagnostic = "localisation/robot_localisation"

# services = RobotServices()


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
        self.robot.subscribe_traj_event(
            "zone_enter", "work", 1.0, lambda: self.robot.move_implement("down")
        )
        self.robot.subscribe_traj_event(
            "zone_exit", "work", 2.0, lambda: self.robot.move_implement("up")
        )
        # services.call_path_following('start')
        self.fsm.transit("stopped")

    def update(self):
        if self.robot.is_diagnostic_ok(loc_diagnostic):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        if matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        if not self.robot.is_diagnostic_ok(path_diagnostic):
            self.fsm.transit("idle")


class ManualPath(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")


def load(fsm: Fsm):
    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("manual_path", ManualPath)

    fsm.start("stopped")
