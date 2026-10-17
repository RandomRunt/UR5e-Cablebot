"""Optional future D435 port localisation, independent of connector detection."""
def detect_ports(rgb, depth, camera_info):
    # TODO: identify known port IDs/types and estimate full port-mouth poses.
    # Return PortDetection messages; never silently override registered URDF targets.
    raise NotImplementedError('Visual port detection is not implemented')
