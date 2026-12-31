"""ROS scan and simulation-time input contract for the A1."""

SCAN_TOPICS = {'front': '/scan_front', 'back': '/scan_back'}
SCAN_SAMPLES = 241
MAX_SAMPLE_SKEW_NS = 300_000_000


def stamp_ns(stamp):
    """ROS simulation time. Zero means the source provided no usable timestamp."""
    if stamp is None or stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    return stamp.sec * 1_000_000_000 + stamp.nanosec or None
