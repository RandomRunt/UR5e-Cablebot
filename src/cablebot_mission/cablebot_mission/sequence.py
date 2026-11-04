"""Small, ROS-independent step sequencer. Failures never advance the stage.

Full cycle for one cable (see docs/MOTION_PLANNING.md "Mission cycle"):
home -> D435 scan of cables and port box -> above the cable -> close-up grasp pose ->
grip -> lift -> above the port box (waypoint 2) -> close-up port check -> turn the
gripper above the port -> insert -> release -> retreat -> home. `restart()` begins the
next cable.
"""
STEPS = ('home', 'scan_workspace', 'move_cable', 'observe_depth', 'open_gripper',
         'approach', 'close_gripper', 'lift', 'move_fixture', 'observe_ports', 'move_insert',
         'pre_insert', 'insert', 'release', 'retreat', 'return_home')
NEXT_CABLE = STEPS.index('scan_workspace')


class Sequence:
    def __init__(self):
        self.index = 0
        self.failed = False
        self.cycle = 0

    @property
    def next_step(self):
        return STEPS[self.index] if self.index < len(STEPS) else 'complete'

    def advance(self):
        if self.failed:
            raise RuntimeError('Reset required after a failed operation')
        self.index += 1

    def restart(self):
        """Next cable: skip the initial home move, keep the failure latch."""
        if self.failed:
            raise RuntimeError('Reset required after a failed operation')
        self.index = NEXT_CABLE
        self.cycle += 1

    def fail(self):
        self.failed = True
