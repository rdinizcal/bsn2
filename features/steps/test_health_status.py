"""pytest-bdd scenarios + step definitions for ../health_status.feature.

Self-contained, same structure as test_check_bsn.py. Assumes the system
under test is already running - either launched manually or via
../test/test_health_status_bdd.py's launch_testing harness, which
runs this file as a `pytest` subprocess (see test_check_bsn_bdd.py for why).
"""

import os
import sys

from pytest_bdd import given, scenarios, then, when

from conftest import SENSOR_READING_CAPTURE_S, _kill_central_hub  # noqa: E402

FEATURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(FEATURES_DIR, "steps"))

from utils.observations import observe  # noqa: E402
from utils.reading_oracles import (  # noqa: E402
    assert_silent_with_readings, require_readings, require_transition, valid_percentage,
)
from utils.typed_observation import reading_observer  # noqa: E402

THERMOMETER_TOPIC = "/sensor_data/thermometer"

# Generates one test per Scenario in health_status.feature.
scenarios(os.path.join(FEATURES_DIR, "health_status.feature"))


@given("the central hub is unable to process incoming readings")
def central_hub_unable_to_process(bdd, reading_observers):
    bdd.observer = reading_observers(THERMOMETER_TOPIC)
    bdd.observer.positive_control("thermometer")
    _kill_central_hub()


@when("the thermometer reports a new vital sign reading")
def thermometer_reports_reading_with_hub(bdd):
    with reading_observer(THERMOMETER_TOPIC) as observer:
        bdd.reading_window = observer.capture(SENSOR_READING_CAPTURE_S, "health_status")


@when("the thermometer reports a reading")
def thermometer_reports_reading_bounded(bdd):
    bdd.reading_window = bdd.observer.capture(5.0, "after_hub_loss", require_hub=False)


@then("a patient health status derived from that reading should be available")
def patient_health_status_available(bdd):
    window = bdd.reading_window
    readings = require_readings(window, "thermometer")
    values = [row["patient_status"] for row in window["hub"]]
    assert values and all(map(valid_percentage, values)), "No valid patient health status was observed"
    pairs = require_transition(readings, window["hub"], ("sensor_datapoint",), ("trm_data",))
    observe("health_status_matches", pairs=pairs, distinct_patient_status=len(set(values)))


@then("no new patient health status should be produced for that reading")
def no_new_health_status_produced(bdd):
    assert_silent_with_readings(bdd.reading_window, "thermometer")
