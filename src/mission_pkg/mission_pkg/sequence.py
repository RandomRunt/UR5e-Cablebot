"""Small, ROS-independent step sequencer. Failures never advance the stage."""
STEPS = ('observe_workspace', 'move_cable', 'observe_depth', 'open_gripper',
         'approach', 'close_gripper', 'lift', 'move_fixture')

class Sequence:
    def __init__(self):
        self.index = 0
        self.failed = False

    @property
    def next_step(self):
        return STEPS[self.index] if self.index < len(STEPS) else 'complete'

    def advance(self):
        if self.failed:
            raise RuntimeError('Reset required after a failed operation')
        self.index += 1

    def fail(self):
        self.failed = True
