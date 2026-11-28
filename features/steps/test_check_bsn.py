"""pytest-bdd scenarios + step definitions for ../check_bsn.feature (ported from ../steps/check_bsn_steps.py).
Assumes the system under test is already running, launched manually or by ../test/test_check_bsn_bdd.py's
launch_testing harness."""

import os
import sys

from pytest_bdd import given, parsers, scenarios, then, when

from conftest import (  # noqa: E402
    SENSORS, SENSOR_READING_CAPTURE_S, _kill_central_hub,
    _sensor_topic, patient_vital_pinned_to_high_risk,
)

FEATURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(FEATURES_DIR, "steps"))

from utils.observations import observe  # noqa: E402
from utils.reading_oracles import (  # noqa: E402
    MissingObservation, assert_silent_with_readings, require_readings, require_transition,
)
from utils.typed_observation import reading_observer  # noqa: E402

# Generates one test per Scenario/Outline row in check_bsn.feature.
scenarios(os.path.join(FEATURES_DIR, "check_bsn.feature"))

# patient_params.yaml's name for blood oxygenation (sic - it is spelled that
# way throughout both stacks, including ROS1's own patient.launch).
OXIMETER_VITAL_SIGN = "oxigenation"

# Longer than the shared reading step's window: the pinned state only re-rolls every 5s
# (oxigenation_Change 0.2), then the oximeter (1 Hz) collects and the hub echoes it.
HIGH_RISK_CAPTURE_S = 25.0

@given("the central hub is unavailable")
def central_hub_unavailable(bdd, reading_observers):
    bdd.observer = reading_observers(_sensor_topic("the oximeter"))
    bdd.observer.positive_control("oximeter")
    _kill_central_hub()


@when(parsers.parse("{sensor} reports a new vital sign reading"))
def observe_reading(bdd, sensor):
    if hasattr(bdd, "observer"):
        bdd.reading_window = bdd.observer.capture(
            SENSOR_READING_CAPTURE_S, "after_hub_loss", require_hub=False,
        )
    else:
        with reading_observer(_sensor_topic(sensor)) as observer:
            bdd.reading_window = observer.capture(SENSOR_READING_CAPTURE_S, "reading_propagation")


@then(parsers.parse(
    "the central hub should receive that reading with the value reported by {sensor}"
))
def hub_receives_reading(bdd, sensor):
    info = SENSORS[sensor]
    hub_field = f"{info['hub_field']}_data"
    readings = require_readings(bdd.reading_window, info["key"])
    pairs = require_transition(readings, bdd.reading_window["hub"], ("sensor_datapoint",), (hub_field,))
    observe("reading_matches", pairs=pairs)


@when("the oximeter reports a blood oxygenation reading outside its normal range")
def oximeter_reports_out_of_range_reading(bdd):
    with patient_vital_pinned_to_high_risk(OXIMETER_VITAL_SIGN):
        with reading_observer(_sensor_topic("the oximeter")) as observer:
            bdd.reading_window = observer.capture(HIGH_RISK_CAPTURE_S, "high_risk_propagation")


@then("the central hub should classify the patient risk for blood oxygenation as high")
def hub_classifies_high_risk(bdd):
    # HighRisk1 stimulus in oximeter.yaml, strictly below the shared boundary
    # with MidRisk1. The transmitted risk is calculated in the sensor.
    readings = require_readings(bdd.reading_window, "oximeter")
    outside = [row for row in readings if row["sensor_datapoint"] < 55.0]
    if not outside:
        raise MissingObservation("The controlled patient never produced a HighRisk1 oximeter reading")
    assert any(66.0 <= row["risk"] <= 100.0 for row in outside), (
        "No out-of-range oximeter reading was published with a high risk"
    )
    pairs = require_transition(
        readings, bdd.reading_window["hub"], ("sensor_datapoint", "risk"), ("oxi_data", "oxi_risk"),
        eligible=lambda row: row["sensor_datapoint"] < 55.0 and 66.0 <= row["risk"] <= 100.0,
    )
    observe("high_risk_matches", pairs=pairs)


@then("no patient risk level should be reported for that reading")
def no_patient_risk_reported(bdd):
    assert_silent_with_readings(bdd.reading_window, "oximeter")
