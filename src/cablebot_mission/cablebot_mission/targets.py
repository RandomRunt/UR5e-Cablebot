"""Which cable goes to which port, and which ports are already closed. Pure logic, no ROS.

Selection: the operator picks a cable and a port on the dashboard map (base_link x-y and
the types shown there). It lasts one cycle. Closed ports: a port the mission released a
plug into, or one the camera sees a same-type cable head on top of (within `on_top`).
Both are cleared by a mission reset. Ports are told apart by position (`match`), since
detection ids are not stable between frames.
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


class Targets:
    def __init__(self, on_top=0.01, match=0.02):
        self.on_top = on_top
        self.match = match
        self.selection = None   # {'cable': {x, y, type}, 'port': {x, y, type}}
        self.closed = []        # [{x, y, type, source}]

    def is_closed(self, xy):
        return any(math.dist(xy, (c['x'], c['y'])) <= self.match for c in self.closed)

    def cable_blocked(self, xy):
        """A cable head on a closed port is plugged in: never pick it."""
        return self.is_closed(xy)

    def select(self, cable_xy, cable_type, port_xy, port_type):
        if cable_type not in TYPES or port_type not in TYPES:
            raise ValueError('Unknown cable or port type')
        if cable_type != port_type:
            raise ValueError(f'A {cable_type} cable does not fit a {port_type} port')
        if self.is_closed(port_xy):
            raise ValueError('That port is already closed')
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
        self.selection = None
        self.closed = []

    def as_dict(self):
        return dict(selection=self.selection, closed=list(self.closed))
