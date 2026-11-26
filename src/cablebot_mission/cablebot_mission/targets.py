"""Which cable goes to which port, and which ports are already closed. Pure logic, no ROS.

Selection: the operator picks a cable and a port on the dashboard map (base_link x-y and
the types shown there). It lasts one cycle. Closed ports: a port the mission released a
plug into, or one the camera sees a same-type cable head on top of (within `on_top`).
Closed ports are kept across stage retries, the next cable and Continue after a failure; only
the manual full reset clears them (the workspace is then assumed reset by hand). A port within
`clearance` of a closed one is blocked: the gripper body hangs over its neighbours while
inserting, and would hit the plug already in. Without a choice, the leftmost open port (as drawn
on the dashboard map: largest base_link y) is taken. Ports are told apart by position
(`match`), since detection ids are not stable between frames.
"""
import math

TYPES = ('usb_a', 'rj45')


class ChoiceConflict(Exception):
    """A re-check disagrees with the chosen cable/port: stop and let the operator choose again.

    need: 'cable' (choose a cable and port again; the cable is not gripped yet) or 'port'.
    Not a RuntimeError on purpose: it must not be swallowed by fallbacks or retried.
    """

    def __init__(self, message, need):
        super().__init__(message)
        self.need = need


class NothingLeft(Exception):
    """No cable left to pick, or no free port for the cable: the run of cables ends cleanly.

    Not a RuntimeError, so scan fallbacks and stage retries never swallow it.
    """


def leftmost_key(xy):
    """Sort key: the leftmost port on the dashboard map (x up, y left) first."""
    return -xy[1]


class Targets:
    def __init__(self, on_top=0.01, match=0.02, clearance=0.0):
        self.on_top = on_top
        self.match = match
        self.clearance = clearance
        self.selection = None   # {'cable': {x, y, type}, 'port': {x, y, type}}
        self.closed = []        # [{x, y, type, source}]

    def is_closed(self, xy):
        return any(math.dist(xy, (c['x'], c['y'])) <= self.match for c in self.closed)

    def too_close(self, xy):
        """Within `clearance` of a closed port (but not that port itself)."""
        return not self.is_closed(xy) and any(
            math.dist(xy, (c['x'], c['y'])) <= self.clearance for c in self.closed)

    def available(self, xy):
        return not self.is_closed(xy) and not self.too_close(xy)

    def cable_blocked(self, xy):
        """A cable head on a closed port is plugged in: never pick it."""
        return self.is_closed(xy)

    def select(self, cable_xy, cable_type, port_xy, port_type):
        # The cable may have no recognised connector head (any other label, e.g. 'unknown').
        if port_type not in TYPES:
            raise ValueError('Unknown port type')
        # The labels may disagree: a manual choice is taken as correct whatever the vision
        # calls the cable and the port.
        if self.is_closed(port_xy):
            raise ValueError('That port is already closed')
        if self.too_close(port_xy):
            raise ValueError('That port is within %.0f mm of a filled port: the gripper would hit '
                             'the plug in it' % (1000 * self.clearance))
        if self.cable_blocked(cable_xy):
            raise ValueError('That cable is already plugged into a port')
        self.selection = dict(cable=dict(x=cable_xy[0], y=cable_xy[1], type=cable_type),
                              port=dict(x=port_xy[0], y=port_xy[1], type=port_type))

    def clear_selection(self):
        self.selection = None

    def mark_closed(self, xy, port_type, source):
        """Returns True when the port was not closed before."""
        if self.is_closed(xy):
            return False
        self.closed.append(dict(x=float(xy[0]), y=float(xy[1]), type=port_type, source=source))
        if self.selection and math.dist(xy, (self.selection['port']['x'], self.selection['port']['y'])) <= self.match:
            self.selection = None   # its port is now taken
        return True

    def update_from_vision(self, cables, ports):
        """cables, ports: [(type, (x, y))] from fresh detections. Closes every port with a cable
        head of the same type within `on_top` of it. Returns the newly closed ports."""
        closed = []
        for port_type, port_xy in ports:
            if any(cable_type == port_type and math.dist(cable_xy, port_xy) <= self.on_top
                   for cable_type, cable_xy in cables):
                if self.mark_closed(port_xy, port_type, 'vision'):
                    closed.append((port_type, port_xy))
        return closed

    def reset(self):
        """Manual full reset: the workspace was reset by hand, so every port is open again."""
        self.selection = None
        self.closed = []

    def as_dict(self):
        return dict(selection=self.selection, closed=list(self.closed), clearance=self.clearance)
