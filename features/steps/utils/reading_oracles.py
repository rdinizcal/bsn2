"""Checks over published ROS 2 messages shared by the selected BDD cases."""

from bisect import bisect_left, bisect_right
from math import isfinite


class MissingObservation(RuntimeError):
    """The stimulus or the observation window could not exercise the criterion."""


def stamp_ns(message):
    stamp = message["header"]["stamp"]
    return stamp["sec"] * 1_000_000_000 + stamp["nanosec"]


def valid_readings(messages, sensor_type):
    return [
        msg for msg in messages
        if msg["sensor_type"] == sensor_type and stamp_ns(msg) > 0
        and isfinite(msg["sensor_datapoint"]) and msg["sensor_datapoint"] >= 0
    ]


def valid_percentage(value):
    return isfinite(value) and 0 <= value <= 100


def require_readings(window, sensor_type):
    readings = valid_readings(window["sensor"], sensor_type)
    if not readings:
        raise MissingObservation(f"No valid reading from {sensor_type} in the observation window")
    return readings


def require_transition(readings, target, sensor_fields, hub_fields, eligible=None):
    """Find a changed input echoed after publication and before the next input.

    An observed preceding hub value helps distinguish a new propagation from a
    retained value. ROS messages here have comparable header clocks, but the hub
    stamps its own outputs and carries no identifier for the original reading.
    """
    readings = sorted(readings, key=stamp_ns)
    target = sorted(target, key=stamp_ns)
    target_times = [stamp_ns(message) for message in target]
    pairs = []
    candidate_count = 0
    for i, (previous, current) in enumerate(zip(readings, readings[1:]), start=1):
        previous_stamp, current_stamp = stamp_ns(previous), stamp_ns(current)
        before = tuple(previous[field] for field in sensor_fields)
        after = tuple(current[field] for field in sensor_fields)
        if current_stamp <= previous_stamp or before == after:
            continue
        if eligible is not None and not eligible(current):
            continue
        candidate_count += 1
        k = bisect_left(target_times, current_stamp) - 1
        if k < 0 or target_times[k] < previous_stamp:
            continue
        if tuple(target[k][field] for field in hub_fields) != before:
            continue
        stop = (
            bisect_left(target_times, stamp_ns(readings[i + 1]))
            if i + 1 < len(readings) else len(target)
        )
        for j in range(bisect_right(target_times, current_stamp), stop):
            if tuple(target[j][field] for field in hub_fields) == after:
                pairs.append({"sensor": current, "hub": target[j],
                              "previous_sensor": previous, "previous_hub": target[k],
                              "delta_ns": target_times[j] - current_stamp})
                break
    if not candidate_count:
        raise MissingObservation("No distinguishable change in the sensor stimulus was captured")
    assert pairs, "No hub output propagated a changed reading in its publication interval"
    return pairs


def assert_silent_with_readings(window, sensor_type):
    """Silence is only interpretable when the input stream remains observable."""
    require_readings(window, sensor_type)
    assert not window["hub"], f"Observed {len(window['hub'])} hub outputs after the hub stopped"
