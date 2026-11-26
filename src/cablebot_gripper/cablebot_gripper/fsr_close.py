"""Close further in small servo steps until the FSR reaches a threshold (no ROS, no serial).

Raw ADC counts only: this is contact evidence, not a calibrated force or verified retention.
"""
import time


def close_until_fsr(send, read, angle, limit, step, threshold, stall_time, change, now=time.monotonic,
                    contact=0, contact_time=None):
    """Step the servo from `angle` toward `limit` until read() >= threshold.

    send(angle) commands one servo angle and returns when the firmware reports it complete.
    read() returns the latest raw FSR ADC, or None without a fresh valid reading.
    Stops early when the reading has not moved by more than `change` counts for `stall_time`
    seconds (whatever its value): the servo is then put back at the angle of the last change,
    so it does not keep straining against a blocked jaw. While the reading is still below
    `contact` (the jaws have not reached the plug: a narrow plug meets the pad later than the
    close angle) the wait is `contact_time` instead, so the first steps are not mistaken for a
    stall. Returns (outcome, angle, reading) with
    outcome 'reached', 'stalled', 'limit' or 'no_fsr'.
    """
    direction = 1.0 if limit > angle else -1.0
    reference = read()
    reference_angle, changed_at = angle, now()
    while True:
        value = read()
        if value is None:
            return 'no_fsr', angle, None
        if reference is None or abs(value - reference) > change:
            reference, reference_angle, changed_at = value, angle, now()
        if value >= threshold:
            return 'reached', angle, value
        wait = contact_time if contact_time is not None and value < contact else stall_time
        if now() - changed_at >= wait:
            if angle != reference_angle:
                send(reference_angle)
            return 'stalled', reference_angle, value
        if angle == limit:
            return 'limit', angle, value
        angle = min(angle + step, limit) if direction > 0 else max(angle - step, limit)
        send(angle)
