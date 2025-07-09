# from romea_control_switcher.core import Robot, RobotServices, State, JOY_BUTTON_START, Divergence
from romea_control_switcher.core import State, JOY_BUTTON_START, Fsm


# path_steer_topic = "path_following/path_following/cmd_steer"
# edge_steer_topic = "edge_following/following/cmd_steer"
edge_diagnostic = 'edge_following/following'
path_diagnostic = "path_matching"
loc_diagnostic = "localisation/robot_to_world_localisation"
edge_trajectory_topic = "edge_following/followed_trajectory"

div_threshold_low = 0.3
div_threshold_high = 0.6
edge_side = "left"

# robot = Robot()
# services = RobotServices(edge_enabled=True)
# divergence = Divergence("edge_following/following/followed_trajectory")


# def loc_and_matching_ok(robot: Robot):
#   return robot.is_diagnostic_ok(path_diagnostic)


def load(fsm: Fsm):
    fsm.add_state("stopped", Stopped)
    fsm.add_state("initialization", Initialization)
    fsm.add_state("idle", Idle)
    fsm.add_state("path", Path)
    fsm.add_state("edge", Edge)

    # robot.set_diagnostic_callback(lambda d: diagnostic_callback(fsm, d))

    fsm.start("stopped")


def diagnostic_callback(fsm: Fsm, diagnostics: dict):
    if not ("remote_monitoring" in diagnostics and diagnostics["remote_monitoring"].is_ok()):
        if fsm.cur_state_name != fsm.initial_state_name:
            fsm.reset(self_transit=False)


class Stopped(State):
    def on_init(self):
        self.initialized = False

    def on_entry(self):
        self.robot.command.subscribe(None)
        self.robot.command.send_stop()

        # if not robot.is_diagnostic_ok(loc_diagnostic):
        if not self.initialized:
            self.initialized = True
            self.fsm.transit("initialization")

    def update(self):
        if self.fsm.is_button_pressed(JOY_BUTTON_START):
            self.fsm.transit("idle")


class Initialization(State):
    def on_entry(self):
        # services.call_edge_detection('start')
        # services.call_edge_following('follow_line', edge_side)
        # services.call_edge_following('start')
        # services.call_path_following('start')


        self.fsm.node.get_logger().info("initialize robot implement and traj events")
        self.robot.implement_enabled = True
        self.robot.subscribe_traj_event(
            "zone_enter", "work", 2.0, lambda: self.robot.move_implement("down")
        )
        self.robot.subscribe_traj_event(
            "zone_exit", "work", 2.0, lambda: self.robot.move_implement("up")
        )

        self.fsm.node.get_logger().info("create divergence")
        self.fsm.create_divergence(edge_trajectory_topic)

    def update(self):
        if self.robot.is_diagnostic_ok(loc_diagnostic):
            self.fsm.transit("stopped")


class Idle(State):
    def on_entry(self):
        self.robot.command.subscribe(None)
        self.update()

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        # edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)
        edge_valid = True

        if self.fsm.divergence.get() < div_threshold_low:
            self.fsm.transit("edge")
        elif not matching_valid and edge_valid:
            self.fsm.transit("edge")
        elif matching_valid:
            self.fsm.transit("path")


class Path(State):
    def on_entry(self):
        self.robot.command.subscribe("path_following")

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        # edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)
        edge_valid = True

        if edge_valid and self.fsm.divergence.get() < div_threshold_low:
            self.fsm.transit("edge")
        elif not matching_valid:
            self.fsm.transit("idle")


class Edge(State):
    def on_entry(self):
        self.robot.command.subscribe("edge_following")

    def update(self):
        matching_valid = self.robot.is_diagnostic_ok(path_diagnostic)
        # edge_valid = self.robot.is_diagnostic_ok(edge_diagnostic)
        edge_valid = True

        if not edge_valid:
            self.fsm.transit("idle")
        elif matching_valid and self.fsm.divergence.get() > div_threshold_high:
            self.fsm.transit("path")
