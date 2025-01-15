from .robot import Robot


class State:
    def __init__(self, name: str, robot: Robot, fsm):
        self.name: str = name
        self.robot: Robot = robot
        self.fsm = fsm

    def on_init(self):
        """Called after __init__()"""
        pass

    def on_entry(self):
        """Called after the fsm transit to this state"""
        pass

    def on_exit(self):
        """Called before the fsm transit to another state"""
        pass

    def update(self):
        """Called at a fixed rate (configurable in the fsm) when this state is the current one"""
        pass
