"""Controlled positive and negative observations for the revised ROS 2 oracles."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "features/steps"))
from utils.reading_oracles import (  # noqa: E402
    MissingObservation, assert_silent_with_readings, require_transition, valid_percentage,
)


def sensor(value, stamp, risk=10.0):
    return {
        "header": {"stamp": {"sec": 100 + stamp // 1000, "nanosec": stamp % 1000 * 1_000_000}},
        "sensor_type": "thermometer", "sensor_datapoint": value, "risk": risk,
    }


def hub(value, stamp, risk=10.0):
    return {
        "header": sensor(value, stamp)["header"],
        "trm_data": value, "trm_risk": risk, "patient_status": 0.0,
    }


def test_transition_matches_value_after_publication_across_seconds():
    pairs = require_transition([sensor(37.0, 900), sensor(38.0, 990), sensor(39.0, 1200)],
                               [hub(37.0, 950), hub(38.0, 1010)],
                               ("sensor_datapoint",), ("trm_data",))
    assert pairs[0]["delta_ns"] == 20_000_000


@pytest.mark.parametrize("targets", [
    [hub(38.0, 800), hub(37.0, 950)],
    [hub(37.0, 950), hub(38.0, 1200)],
    [hub(38.0, 950), hub(38.0, 1010)],
    [hub(37.0, 950), hub(99.0, 1010)],
])
def test_intersection_or_stale_values_do_not_establish_a_transition(targets):
    with pytest.raises(AssertionError, match="No hub output"):
        require_transition([sensor(37.0, 900), sensor(38.0, 990), sensor(39.0, 1200)],
                           targets, ("sensor_datapoint",), ("trm_data",))


def test_constant_input_cannot_discriminate_new_output_from_retained_value():
    with pytest.raises(MissingObservation):
        require_transition([sensor(37.0, 900), sensor(37.0, 990)], [hub(37.0, 1000)],
                           ("sensor_datapoint",), ("trm_data",))


def test_high_risk_is_matched_with_its_own_reading():
    def check(target):
        return require_transition(
            [sensor(80.0, 900, 10.0), sensor(25.0, 990, 80.0)], target,
            ("sensor_datapoint", "risk"), ("trm_data", "trm_risk"),
            eligible=lambda msg: msg["sensor_datapoint"] < 55 and msg["risk"] >= 66,
        )
    assert check([hub(80.0, 950, 10.0), hub(25.0, 1010, 80.0)])
    with pytest.raises(AssertionError):
        check([hub(80.0, 950, 10.0), hub(40.0, 1010, 80.0), hub(25.0, 1100, 40.0)])


def test_silence_with_valid_input():
    assert_silent_with_readings({"sensor": [sensor(37.0, 500)], "hub": []}, "thermometer")


@pytest.mark.parametrize("messages", [[], [sensor(float("nan"), 900)], [sensor(-1.0, 900)]])
def test_silence_with_empty_or_invalid_input_is_inconclusive(messages):
    with pytest.raises(MissingObservation):
        assert_silent_with_readings({"sensor": messages, "hub": []}, "thermometer")


def test_zero_filled_hub_output_is_still_an_output():
    with pytest.raises(AssertionError):
        assert_silent_with_readings({"sensor": [sensor(37.0, 500)], "hub": [hub(0.0, 550, 0.0)]},
                                    "thermometer")


@pytest.mark.parametrize("value,expected", [(0, True), (100, True), (-1, False), (101, False),
                                            (float("nan"), False), (float("inf"), False)])
def test_health_status_is_a_finite_percentage(value, expected):
    assert valid_percentage(value) is expected
