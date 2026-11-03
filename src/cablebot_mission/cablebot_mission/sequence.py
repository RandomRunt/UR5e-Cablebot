"""Small, ROS-independent step sequencer. Failures never advance the stage.

Full cycle for one cable (see docs/MOTION_PLANNING.md "Mission cycle"):
home -> observation pose -> depth type/grasp -> grip -> back to the observation
pose -> rotate TCP above the URDF port -> insert -> release -> up and back above
the port -> home. `restart()` begins the next cable.
"""
STEPS = ('home', 'move_cable', 'observe_depth', 'open_gripper',
         'approach', 'close_gripper', 'lift', 'move_fixture', 'pre_insert', 'insert',
         'release', 'retreat', 'return_home')
NEXT_CABLE = STEPS.index('move_cable')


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
