"""Shared speed-scaling helper for action trajectories.

The safety limits node owns the final acceleration-limited write path in
``helpers.slew``.  This module only contains the action-side speed scaler used
to make a multi-joint move finish together.  It never changes a target or a
path; it only computes per-joint speeds.
"""


def synchronized_speeds(travels, caps):
    """Return per-joint speeds that make every moving joint arrive together.

    ``travels`` is the remaining unsigned travel [rad] per joint and ``caps``
    the per-joint cruise cap [rad/s].  The joint with the longest travel time
    sets the shared period; every other moving joint is slowed to
    ``travel / period`` so all of them finish at roughly the same time.  A
    joint with no travel or no cap keeps a zero speed.  The function only
    scales speed: it never changes a target or a sign.
    """
    speeds = [0.0] * len(travels)
    moving = [
        index for index in range(len(travels))
        if float(travels[index]) > 0.0 and float(caps[index]) > 0.0
    ]
    if not moving:
        return speeds
    period = max(
        float(travels[index]) / float(caps[index])
        for index in moving)
    return [
        float(travels[index]) / period if index in moving else 0.0
        for index in range(len(travels))
    ]
