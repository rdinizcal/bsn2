"""pytest-bdd scenarios + step definitions for ../data_persistance.feature.
Same structure as test_check_bsn.py / test_health_status.py; assumes the system under test is already running."""

import os
import sys
import time
import threading
import uuid
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from bsn_interfaces.msg import Status, Persist

import pytest
from pytest_bdd import given, when, scenario, then

from conftest import LOGGER_NODE, PERSIST_TOPIC, SENSORS, _sensor_topic  # noqa: E402

FEATURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(FEATURES_DIR, "steps"))

THERMOMETER_TOPIC = _sensor_topic("the thermometer")
FEATURE_FILE = os.path.join(FEATURES_DIR, "data_persistance.feature")

THERMOMETER_NODE = SENSORS["the thermometer"]["node"]

# BDD06 checks forwarding; BDD07 retains the unsupported storage-failure contract.

FAILURE_SCENARIO_IS_UNSATISFIABLE = (
    "gap in both versions, not a regression: no storage-failure branch in ROS1 (DataAccess.cpp) or "
    "ROS2 (logger.py); ROS1's old 'fail' check passed only via /g4t1's unrelated 'fail' Status. "
    "See ../DATA_PERSISTANCE_GAPS.md"
)


@scenario(FEATURE_FILE, "A marked sensor status reaches the persistence channel (BSN-P08 observation)")
def test_sensor_status_forwarded_to_persistence_channel():
    pass


@pytest.mark.xfail(reason=FAILURE_SCENARIO_IS_UNSATISFIABLE, strict=True, raises=AssertionError)
@scenario(FEATURE_FILE, "A persistence failure is recorded when the knowledge repository cannot store a reading (BSN-P08)")
def test_persistence_failure_recorded():
    pass


@given("the knowledge repository is experiencing storage failures")
def knowledge_repository_storage_failures(bdd):
    from conftest import _nodes_online
    _nodes_online(LOGGER_NODE, "data_access")
    # Neither port exposes a storage-failure injection API; the Then retains the gap.
    bdd.simulate_persistence_failure = True


@then("a persistence failure record identifying that reading should be available in the system log")
def persistence_failure_recorded(bdd):
    sensor_data = bdd.topic_data[THERMOMETER_TOPIC]
    persist_data = bdd.topic_data[PERSIST_TOPIC]
    failure_values = {
        content
        for content, record_type in zip(persist_data["content"], persist_data["type"])
        if record_type == "PersistenceFailure"
    }
    assert failure_values, (
        f"No persistence failure record was logged while the knowledge "
        f"repository was experiencing storage failures: {persist_data}"
    )
    matched = failure_values & set(sensor_data["sensor_datapoint"])
    assert matched, (
        f"The system log recorded persistence failures ({failure_values}) "
        f"but none identified the thermometer reading actually reported "
        f"({sensor_data['sensor_datapoint']})"
    )


@pytest.fixture
def persistence_probe():
    if not rclpy.ok():
        rclpy.init()
    node = Node("bdd_persistence")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    probe = {'records': [], 'lock': threading.Lock()}

    def receive(msg):
        with probe['lock']:
            probe['records'].append(msg)

    sub = node.create_subscription(Persist, '/persist', receive, 100)
    pub = node.create_publisher(Status, '/log_status', 10)
    probe['publisher'] = pub
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.time() + 10.0
        while time.time() < deadline:
            if pub.get_subscription_count() and sub.get_publisher_count():
                break
            time.sleep(0.05)
        assert pub.get_subscription_count(), 'Logger status input not connected'
        assert sub.get_publisher_count(), 'Persistence output not connected'
        yield probe
    finally:
        executor.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()


@given('the logger persistence channel is ready for a controlled sensor status')
def persistence_ready(persistence_probe):
    pass


@when('a uniquely marked thermometer status is sent to the logger')
def send_marked_status(persistence_probe):
    msg = Status()
    msg.source = THERMOMETER_NODE
    msg.target = '/bdd06/' + uuid.uuid4().hex
    msg.content = 'success'
    persistence_probe['expected'] = msg
    persistence_probe['publisher'].publish(msg)


def matches_status(record, expected):
    return (record.type == 'Status' and record.source == expected.source
            and record.target == expected.target and record.content == expected.content)


@then('a corresponding Status record with the same source target and content reaches persist')
def status_reaches_persist(persistence_probe):
    expected = persistence_probe['expected']
    deadline = time.time() + 10.0
    while time.time() < deadline:
        with persistence_probe['lock']:
            records = list(persistence_probe['records'])
        if any(matches_status(record, expected) for record in records):
            return
        time.sleep(0.01)
    raise AssertionError('No matching Status on /persist for source={} target={}; records={}'.format(
        expected.source, expected.target,
        [(r.type, r.source, r.target, r.content) for r in records]))
