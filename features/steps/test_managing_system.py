"""Managing-system BDD scenarios against the running ROS stack."""

import os
import re
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from pytest_bdd import given, parsers, scenarios, then, when
from rclpy.node import Node

from conftest import LOGGER_NODE, SENSORS, _nodes_online, _direct_graph_node  # noqa: E402

FEATURES_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(FEATURES_DIR, "steps"))

from utils.interface_map import (  # noqa: E402
    ENACTOR_NODE, LOG_COLLECTOR_NODE, NODES as COMPONENT_NODES, PARAM_ADAPTER_NODE,
    RELIABILITY_ENGINE_NODE, CHANNELS as CHANNEL_TOPICS,
)
from utils.parsers import get_rosnode_info_ros2  # noqa: E402

from sampling_rate_oracle import observe_rate, assert_rate_changed
from utils.interface_map import sensor_topic
from bsn_interfaces.msg import SensorData, AdaptationCommand, Persist, Status  # noqa: E402

FEATURE_FILE = os.path.join(FEATURES_DIR, "managing_system.feature")


scenarios(FEATURE_FILE)

def _node_info(node_name):
    """ros2 node info for `node_name`, parsed into publishers/subscribers/services
    (utils.parsers.get_rosnode_info_ros2). Duplicated across test_*.py files because each runs as its own
    pytest subprocess."""
    if os.environ.get("BSN_TRACE_DIRECT_READINESS") == "1":
        _nodes_online(node_name)
        graph = _direct_graph_node()
        namespace, _, name = ("/" + node_name.strip("/")).rpartition("/")
        namespace = namespace or "/"
        return {
            "publishers": [{"topic": topic, "types": types} for topic, types in
                           graph.get_publisher_names_and_types_by_node(name, namespace)],
            "subscribers": [{"topic": topic, "types": types} for topic, types in
                            graph.get_subscriber_names_and_types_by_node(name, namespace)],
        }
    result = subprocess.run(
        ["ros2", "node", "info", f"/{node_name}"],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=5,
    )
    assert result.returncode == 0, f"Failed to get info for /{node_name}: {result.stderr.decode()}"
    return get_rosnode_info_ros2(result.stdout.decode("utf-8").splitlines())


def _has_endpoint(node_name, kind, topic, timeout_s=5.0):
    """Allow DDS endpoint discovery, preserving the required topic and direction."""
    deadline = time.monotonic() + timeout_s
    while True:
        if any(endpoint["topic"] == topic for endpoint in _node_info(node_name)[kind]):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)


# ---------------------------------------------------------------------------
# Scenario "The system log receives each topic collected by the log collector".
# ---------------------------------------------------------------------------

@given("the system log is running")
def system_log_is_running():
    _nodes_online(LOGGER_NODE)


@then(parsers.parse("the system log should subscribe to {topic} published by the log collector"))
def system_log_subscribes_to_collector_topic(topic):
    # A topology claim is only meaningful checked from both ends - see
    # test_target_system.py's _assert_wired for the same reasoning.
    collector_topic = CHANNEL_TOPICS[topic]

    assert _has_endpoint(LOG_COLLECTOR_NODE, "publishers", collector_topic), (
        f"{LOG_COLLECTOR_NODE} does not publish {collector_topic}"
    )

    assert _has_endpoint(LOGGER_NODE, "subscribers", collector_topic), (
        f"{LOGGER_NODE} does not subscribe to {collector_topic}"
    )


# ---------------------------------------------------------------------------
# Topology scenarios involving /enactor and /reli_engine.
# ---------------------------------------------------------------------------

@given("the adaptation enactor is running")
def adaptation_enactor_running():
    _nodes_online(ENACTOR_NODE)


@then(parsers.parse('{component} should subscribe to "{channel}" published by {publisher}'))
def component_subscribes_to_channel(component, channel, publisher):
    topic = CHANNEL_TOPICS[channel]
    assert _has_endpoint(COMPONENT_NODES[publisher], "publishers", topic), (
        f"{COMPONENT_NODES[publisher]} does not publish {topic}"
    )
    assert _has_endpoint(COMPONENT_NODES[component], "subscribers", topic), (
        f"{COMPONENT_NODES[component]} does not subscribe to {topic}"
    )


@then(parsers.parse('{component} should publish "{channel}" to {target}'))
def component_publishes_channel_to(component, channel, target):
    topic = CHANNEL_TOPICS[channel]
    assert _has_endpoint(COMPONENT_NODES[component], "publishers", topic), (
        f"{COMPONENT_NODES[component]} does not publish {topic}"
    )
    assert _has_endpoint(COMPONENT_NODES[target], "subscribers", topic), (
        f"{COMPONENT_NODES[target]} does not subscribe to {topic}"
    )


# G4/G5 behavioral scenarios: mirror ROS1's real checks (thresholded waits, peak stabilization, persistence).
# The assertions are the acceptance criteria; ../MANAGING_SYSTEM_GAPS.md is the gap report.

# ROS1's G4/G5 tests use /g3t1_1 (the oximeter) as the reference sensor, as does the feature text.
# BASELINE_FREQUENCY_HZ is its configured rate (sensor/config/oximeter.yaml).
BASELINE_FREQUENCY_HZ = 1.0
FAIL_STREAM_INTERVAL_S = 0.5
# ROS1 waited up to 30s for a MAPE-K engine cycle to react; kept the same
# here since this is the ideal-world target, not a tuned-down shortcut.
ADAPTATION_WAIT_S = 30.0
PEAK_STABLE_TIMEOUT_S = 15.0
PEAK_STABLE_QUIET_S = 2.5
STABILIZATION_S = 5.0

# Topic the enactor publishes every AdaptationCommand to (logger.py persists it and relays it to
# /reconfigure); the "failed adaptation attempt" scenario impersonates that publish, as ROS1's does.
LOG_ADAPT_TOPIC = "/log_adapt"

_FREQ_ACTION_RE = re.compile(r"freq=([\d.eE+-]+)")


class _FailStatusStream:
    """Publish at the ROS1 stimulus cadence without CLI startup per message."""

    def __init__(self, sensor_node, interval=FAIL_STREAM_INTERVAL_S):
        self._node = Node("bdd_fail_status_stream")
        self._publisher = self._node.create_publisher(Status, "/log_status", 10)
        self._message = Status(source=sensor_node, target="/logger", content="fail")
        self._interval = interval
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        deadline = time.monotonic() + 5.0
        while not self._publisher.get_subscription_count() and time.monotonic() < deadline:
            time.sleep(0.05)
        assert self._publisher.get_subscription_count(), "No subscriber for failure stimulus"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            self._publisher.publish(self._message)
            self._stop.wait(self._interval)

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._node is not None:
            self._node.destroy_node()
            self._node = None


class _AdaptationCommandLog:
    """Persistent rclpy subscriber to /log_adapt, filtered by target, standing in for
    ROS1's SharedAdaptationTests: keeps every command's time and frequency; steps mark a `since_index`
    to ignore commands from earlier scenarios."""

    def __init__(self, topic):
        if not rclpy.ok():
            rclpy.init()
        self._node = Node("bdd_managing_system_adaptation_log")
        self._lock = threading.Lock()
        self._commands = []  # [(arrival_time, freq_hz), ...]
        self._node.create_subscription(AdaptationCommand, topic, self._on_command, 50)
        # Explicit executor, not rclpy.spin(node): several nodes here spin from their own threads, and two
        # racing on the shared default executor raise "Executor is already spinning" and silently kill
        # the losing thread (that node stops processing callbacks for the session).
        self._executor = rclpy.executors.SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def _on_command(self, msg):
        match = _FREQ_ACTION_RE.match(msg.action)
        if match and msg.target == SENSORS["the oximeter"]["bsn"]:
            with self._lock:
                self._commands.append((time.time(), float(match.group(1))))

    def since_index(self):
        with self._lock:
            return len(self._commands)

    def _snapshot(self, since_index):
        with self._lock:
            return list(self._commands[since_index:])

    def wait_for_above(self, min_freq, since_index, timeout=ADAPTATION_WAIT_S):
        """Mirrors ROS1's _wait_for_adaptation_command_above: the first command after `since_index`
        with freq strictly greater than `min_freq`, discarding earlier reduce-commands."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            for _, freq in reversed(self._snapshot(since_index)):
                if freq > min_freq:
                    return freq
            time.sleep(0.1)
        return None

    def wait_for_below(self, max_freq, since_index, timeout=ADAPTATION_WAIT_S):
        """Mirrors ROS1's _wait_for_adaptation_command_below."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            for _, freq in reversed(self._snapshot(since_index)):
                if freq < max_freq:
                    return freq
            time.sleep(0.1)
        return None

    def wait_for_any(self, since_index, timeout=ADAPTATION_WAIT_S):
        """Mirrors ROS1's _wait_for_adaptation_command (no direction/threshold
        filter - just presence, e.g. for the 10s time-budget scenario)."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            snapshot = self._snapshot(since_index)
            if snapshot:
                return snapshot[0][1]
            time.sleep(0.1)
        return None

    def wait_for_none(self, since_index, timeout):
        """True if nothing arrives in `timeout`s - for the "no adaptation"
        scenario. Always waits the full timeout (there is nothing to return
        early on when confirming absence)."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            time.sleep(0.1)
        return not self._snapshot(since_index)

    def wait_for_peak_stable(self, since_index, timeout=PEAK_STABLE_TIMEOUT_S, quiet=PEAK_STABLE_QUIET_S):
        """Mirrors ROS1's _wait_for_peak_frequency_stable: waits until the highest commanded frequency stops
        increasing for `quiet` seconds and returns it (the peak the "decreases" Then compares against)."""
        deadline = time.time() + timeout
        peak = None
        seen = since_index
        last_increase = time.time()
        while time.time() < deadline:
            with self._lock:
                snapshot = self._commands[seen:]
                seen = len(self._commands)
            for _, freq in snapshot:
                if peak is None or freq > peak:
                    peak = freq
                    last_increase = time.time()
            if peak is not None and (time.time() - last_increase) > quiet:
                return peak
            time.sleep(0.2)
        return peak

    def wait_stable(self, timeout=STABILIZATION_S):
        """Mirrors ROS1's _wait_for_system_stable: waits until no new
        commands arrive for 2s within `timeout`, so a Given that needs a
        clean baseline isn't contaminated by a previous scenario's tail."""
        deadline = time.time() + timeout
        last_count = -1
        stable_since = None
        while time.time() < deadline:
            with self._lock:
                count = len(self._commands)
            if count == last_count:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since > 2.0:
                    return
            else:
                last_count = count
                stable_since = None
            time.sleep(0.2)

    def shutdown(self):
        self._executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self._node.destroy_node()


@pytest.fixture(scope="module")
def adaptation_log():
    """One persistent subscriber for every G4/G5 scenario (see _AdaptationCommandLog); module-scoped
    so rclpy.init()/shutdown() happens once per pytest subprocess."""
    log = _AdaptationCommandLog(LOG_ADAPT_TOPIC)
    try:
        yield log
    finally:
        log.shutdown()


@pytest.fixture(autouse=True)
def cleanup_stimulus(bdd):
    yield
    stream = getattr(bdd, "fail_stream", None)
    if stream is not None:
        stream.stop()
    disconnected = getattr(bdd, "effector_disconnected", None)
    if disconnected is not None:
        _set_effector_connection(disconnected, True)


class _PersistLog:
    """Persistent rclpy subscriber to /persist (ROS1's SharedAdaptationTests.persist_received). Needed because
    "a failed adaptation attempt is recorded" publishes one message and logger.py's persist_pub is VOLATILE
    QoS, so a subscriber created after that publish would miss it."""

    def __init__(self, topic="/persist"):
        if not rclpy.ok():
            rclpy.init()
        self._node = Node("bdd_managing_system_persist_log")
        self._lock = threading.Lock()
        self._records = []  # [(source, target, type, content), ...]
        self._node.create_subscription(Persist, topic, self._on_record, 50)
        # Explicit executor, not rclpy.spin(node); see _AdaptationCommandLog's __init__ for why sharing
        # the default executor across threads kills a thread silently.
        self._executor = rclpy.executors.SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def _on_record(self, msg):
        with self._lock:
            self._records.append((msg.source, msg.target, msg.type, msg.content))

    def since_index(self):
        with self._lock:
            return len(self._records)

    def publish_adaptation(self, message):
        """Publish the test stimulus through the existing ROS participant.

        A fresh instrumented CLI process may time out before publishing. DDS
        discovery is still required, and the Then still checks the real record.
        """
        publisher = self._node.create_publisher(AdaptationCommand, LOG_ADAPT_TOPIC, 10)
        try:
            deadline = time.monotonic() + 5.0
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                time.sleep(0.05)
            assert publisher.get_subscription_count() > 0, "No subscriber for /log_adapt stimulus"
            for _ in range(5):
                publisher.publish(message)
                time.sleep(0.3)
        finally:
            self._node.destroy_publisher(publisher)

    def wait_for_record(self, target, msg_type, since_index, timeout=10.0, source=None, min_frequency=None):
        """Mirrors ROS1's _wait_for_persist_record: the first record after `since_index` matching
        `target`/`msg_type` (and `source`, if given), polling instead of re-capturing a window. Pass `source`
        when the real /enactor's traffic for the same sensor could also match `target`."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                snapshot = list(self._records[since_index:])
            for rec_source, rec_target, rec_type, content in snapshot:
                if rec_target == target and rec_type == msg_type:
                    if source is not None and rec_source != source:
                        continue
                    if min_frequency is not None:
                        match = _FREQ_ACTION_RE.match(content)
                        if match is None:
                            continue
                        try:
                            frequency = float(match.group(1))
                        except ValueError:
                            continue
                        if not min_frequency < frequency < float("inf"):
                            continue
                    return (rec_source, rec_target, rec_type, content)
            time.sleep(0.05)
        return None

    def shutdown(self):
        self._executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self._node.destroy_node()


@pytest.fixture(scope="module")
def persist_log():
    """Module-scoped, same rationale as `adaptation_log` above."""
    log = _PersistLog()
    yield log
    log.shutdown()


def _set_effector_connection(component_name, connected, timeout=10.0):
    """Calls the EffectorRegister service (as Component.setUp/AdaptationHandler do) to (un)register in
    ParamAdapter.registered_components; mirrors ROS1's `_set_effector_connection`. `component_name` is the
    ROS2 node name without a leading slash."""
    if os.environ.get("BSN_TRACE_DIRECT_READINESS") == "1":
        from bsn_interfaces.srv import EffectorRegister
        probe = _direct_graph_node()
        client = probe.create_client(EffectorRegister, "/EffectorRegister")
        deadline = time.monotonic() + timeout
        try:
            if not client.wait_for_service(timeout_sec=max(0.0, deadline - time.monotonic())):
                raise TimeoutError("EffectorRegister service unavailable")
            future = client.call_async(EffectorRegister.Request(
                name=component_name, connection=bool(connected)))
            rclpy.spin_until_future_complete(
                probe, future, timeout_sec=max(0.0, deadline - time.monotonic()))
            if not future.done():
                raise TimeoutError("EffectorRegister response timeout")
            return future.result().ack
        finally:
            probe.destroy_client(client)
    request_yaml = f"{{name: '{component_name}', connection: {str(bool(connected)).lower()}}}"
    result = subprocess.run(
        ["ros2", "service", "call", "/EffectorRegister",
         "bsn_interfaces/srv/EffectorRegister", request_yaml],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout,
    )
    return b"ack=True" in result.stdout


def _assert_adaptation_logged(bdd, sensor, persist_log):
    """Mirrors ROS1's then_adaptation_logged: /persist should hold a record of the delivered AdaptationCommand,
    identified by its BSN target (e.g. "/g3t1_1"). Uses persist_log instead of a fresh capture because
    persist_pub is VOLATILE QoS and the single relay already happened by the time this runs."""
    sensor_bsn = SENSORS[sensor]["bsn"]
    record = persist_log.wait_for_record(
        target=sensor_bsn, msg_type="AdaptationCommand",
        since_index=bdd.persist_since_index, timeout=5.0,
    )
    assert record is not None, (
        f"An AdaptationCommand for {sensor} was delivered, but no matching "
        f"record reached the system log's /persist (target='{sensor_bsn}' "
        f"expected among type='AdaptationCommand' records)"
    )


def _wait_for_engine_service():
    from bsn_interfaces.srv import EngineRequest
    if not rclpy.ok():
        rclpy.init()
    node = Node("bdd_engine_ready")
    client = node.create_client(EngineRequest, "/EngineRequest")
    try:
        return client.wait_for_service(timeout_sec=20.0)
    finally:
        node.destroy_node()


@given(parsers.parse("the managing system is monitoring the reliability of {sensor}"))
def managing_system_monitoring_reliability(bdd, sensor, adaptation_log, persist_log):
    # Mirrors ROS1's given_monitoring_reliability: the reliability engine is up and the enactor/parameter
    # adapter are ready to act. A real check, so a failure says exactly what is missing.
    _nodes_online(RELIABILITY_ENGINE_NODE, ENACTOR_NODE, PARAM_ADAPTER_NODE)
    bdd.since_index = adaptation_log.since_index()
    _wait_for_engine_service()
    # See _assert_adaptation_logged's docstring: persist_log has been
    # subscribed since before this Given, so nothing published from here on
    # can be missed the way a fresh capture after the fact could be.
    bdd.persist_since_index = persist_log.since_index()


@given(parsers.parse("{sensor} is operating normally with stable reliability"))
def sensor_operating_normally_stable(bdd, sensor, adaptation_log, persist_log):
    _nodes_online(RELIABILITY_ENGINE_NODE, ENACTOR_NODE, PARAM_ADAPTER_NODE)
    # Mirrors ROS1's given_stable_reliability: wait for the engine to settle (no new commands for 2s) before
    # marking since_index, so a leftover command from a previous scenario isn't mistaken for a reaction.
    adaptation_log.wait_stable()
    bdd.since_index = adaptation_log.since_index()
    _wait_for_engine_service()
    bdd.persist_since_index = persist_log.since_index()


@when(parsers.parse("{sensor} repeatedly reports a 'fail' status"))
def sensor_repeatedly_reports_fail_status(bdd, sensor, persist_log):
    bdd.persist_since_index = persist_log.since_index()
    bdd.degradation_start_time = time.time()
    bdd.fail_stream = _FailStatusStream(SENSORS[sensor]["node"])
    bdd.fail_stream.start()


@then(parsers.parse("an adaptation command increasing the sampling rate of {sensor} should be issued"))
def adaptation_command_increasing_rate_issued(bdd, sensor, adaptation_log):
    # Waits specifically for freq > baseline - discards any reduce-command
    # still in flight from a prior scenario's recovery - mirroring ROS1's
    # _wait_for_adaptation_command_above.
    freq = adaptation_log.wait_for_above(BASELINE_FREQUENCY_HZ, bdd.since_index)
    if freq is None:
        bdd.fail_stream.stop()
    assert freq is not None, (
        f"No AdaptationCommand with freq > {BASELINE_FREQUENCY_HZ}Hz arrived "
        f"on {LOG_ADAPT_TOPIC} in {ADAPTATION_WAIT_S}s after "
        f"{sensor} repeatedly reported 'fail' - see "
        f"../MANAGING_SYSTEM_GAPS.md's runtime-breakage section"
    )




@then(parsers.parse("a record of an adaptation command increasing the sampling rate of {sensor} should reach the persistence channel"))
def increase_recorded(bdd, sensor, persist_log):
    try:
        record = persist_log.wait_for_record(
            target=SENSORS[sensor]["bsn"], msg_type="AdaptationCommand",
            since_index=bdd.persist_since_index, timeout=30.0,
            min_frequency=BASELINE_FREQUENCY_HZ,
        )
        assert record is not None, "No new increase-command record reached /persist"
    except BaseException:
        bdd.fail_stream.stop()
        raise

@then(parsers.parse("an adaptation command for {sensor} should be issued within {time_limit} seconds"))
def adaptation_command_within_time_limit(bdd, sensor, time_limit, adaptation_log):
    timeout_s = float(time_limit)
    freq = adaptation_log.wait_for_any(bdd.since_index, timeout=timeout_s)
    elapsed = time.time() - bdd.degradation_start_time
    bdd.fail_stream.stop()
    assert freq is not None, (
        f"No AdaptationCommand ever arrived on {LOG_ADAPT_TOPIC} "
        f"within {time_limit}s - see ../MANAGING_SYSTEM_GAPS.md's "
        f"runtime-breakage section"
    )
    assert elapsed <= timeout_s, (
        f"AdaptationCommand for {sensor} arrived, but {elapsed:.2f}s after "
        f"degradation started - exceeds the {time_limit}s budget"
    )


@given(parsers.parse("{sensor} is operating at an elevated sampling rate"))
def sensor_operating_at_elevated_rate(bdd, sensor, adaptation_log, persist_log):
    _nodes_online(RELIABILITY_ENGINE_NODE, ENACTOR_NODE, PARAM_ADAPTER_NODE)
    initial = _observe_sensor_rate(sensor)
    since = adaptation_log.since_index()
    stream = _FailStatusStream(SENSORS[sensor]["node"], interval=0.05)
    bdd.fail_stream = stream
    try:
        stream.start()
        reliability = _wait_for_degraded_reliability(sensor)
        peak = adaptation_log.wait_for_peak_stable(since)
        assert peak is not None, "BDD18: no frequency command during degradation"
        elevated = _observe_sensor_rate(sensor)
        print(f"BDD18: reliability={reliability}, initial={initial['hz']}, elevated={elevated['hz']}, peak={peak}")
        assert_rate_changed(initial, elevated, 'increase')
        bdd.observed_elevated_rate = elevated
        bdd.peak_frequency_hz = peak
        bdd.since_index = adaptation_log.since_index()
        bdd.persist_since_index = persist_log.since_index()
    finally:
        stream.stop()


def _wait_for_degraded_reliability(sensor):
    from bsn_interfaces.srv import DataAccessRequest
    node = Node("bdd_reliability_probe")
    client = node.create_client(DataAccessRequest, "/DataAccessRequest")
    answer, reliability = "", None
    try:
        assert client.wait_for_service(timeout_sec=10.0), "DataAccessRequest unavailable"
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            future = client.call_async(DataAccessRequest.Request(name="/enactor", query="all:reliability:"))
            rclpy.spin_until_future_complete(node, future, timeout_sec=min(2.0, max(0.0, deadline-time.monotonic())))
            assert future.done(), "Reliability query timed out"
            answer = future.result().content
            for entry in answer.split(';'):
                source, separator, value = entry.partition(':')
                if separator and source.lstrip('/') == SENSORS[sensor]['bsn'].lstrip('/'):
                    reliability = float(value.split(',')[-1])
            if reliability is not None and reliability < 0.882:
                return reliability
            time.sleep(0.2)
        raise AssertionError(f"BDD18: stimulus did not degrade reliability: {reliability}; response={answer!r}")
    finally:
        node.destroy_node()


@when(parsers.parse("the reliability of {sensor} rises above the threshold"))
def reliability_rises_above_threshold(sensor):
    # No new event to trigger: the Given already stopped the fail-status
    # stream, so this is a fixed settle time before checking for a
    # reduce-command - mirrors ROS1's when_reliability_recovers exactly.
    time.sleep(2.0)


@then(parsers.parse("an adaptation command reducing the sampling rate of {sensor} should be issued"))
def adaptation_command_reducing_rate_issued(bdd, sensor, adaptation_log, persist_log):
    assert hasattr(bdd, "peak_frequency_hz"), (
        "peak_frequency_hz not available - the Given never measured a peak "
        "before recovery"
    )
    freq = adaptation_log.wait_for_below(bdd.peak_frequency_hz, bdd.since_index)
    if freq is None:
        raise AssertionError(
            f"No AdaptationCommand with freq < {bdd.peak_frequency_hz:.3f}Hz "
            f"(the measured peak) arrived on {LOG_ADAPT_TOPIC} in "
            f"{ADAPTATION_WAIT_S}s after {sensor}'s reliability recovered - see "
            f"../MANAGING_SYSTEM_GAPS.md's runtime-breakage section")
    _assert_adaptation_logged(bdd, sensor, persist_log)


@when(parsers.parse("the reliability of {sensor} stays above the threshold"))
def reliability_stays_above_threshold(bdd, sensor, adaptation_log):
    time.sleep(3.0)
    bdd.since_index = adaptation_log.since_index()


@then(parsers.parse("adaptation commands for {sensor} should continue in successive observation windows"))
def adaptation_commands_continue(bdd, sensor, adaptation_log):
    since = bdd.since_index
    for window in range(2):
        frequency = adaptation_log.wait_for_any(since, timeout=5.0)
        assert frequency is not None, (
            f"No new AdaptationCommand for {sensor} in observation window "
            f"{window + 1} of 5s; expected continued adaptation"
        )
        since = adaptation_log.since_index()
    bdd.since_index = since


# "A failed adaptation attempt is recorded in the system log": steps mirror ROS1's given_cannot_receive_adaptation /
# when_adaptation_issued / then_adaptation_recorded_despite_failure. The precondition is a reversible routing failure
# (sensor deregistered from ParamAdapter via EffectorRegister, restored in a finally); the process is never touched.

@given(parsers.parse("{sensor} cannot receive adaptation commands"))
def sensor_cannot_receive_adaptation_commands(bdd, sensor, persist_log):
    """Mirrors ROS1's given_cannot_receive_adaptation. Deregisters (not kills) the sensor: the log_adapt -> persist
    path under test never goes through param_adapter, so it only needs "param_adapter cannot route to this sensor"."""
    sensor_node = SENSORS[sensor]["node"]
    _nodes_online(PARAM_ADAPTER_NODE, sensor_node)
    _wait_for_sensor_reading(sensor, timeout=30.0)

    bdd.target_sensor_node = sensor_node
    # Marked before the disconnect/When so the Then can tell this scenario's one-shot command apart from the
    # sensor's leftover /persist traffic from earlier scenarios (see _assert_adaptation_logged).
    bdd.persist_since_index = persist_log.since_index()

    ack = _set_effector_connection(sensor_node, False)
    assert ack, (
        f"EffectorRegister refused to disconnect {sensor_node} from "
        f"{PARAM_ADAPTER_NODE}; the 'cannot receive adaptation commands' "
        f"precondition was not actually established."
    )
    bdd.effector_disconnected = sensor_node


@when(parsers.parse("an adaptation command is issued for {sensor}"))
def adaptation_command_issued_for_sensor(sensor, persist_log):
    """Publish the same synthetic command through a persistent ROS participant.

    The BSN target and synthetic source remain explicit. Five publications follow
    DDS discovery; the Then still requires the matching real /persist record.
    """
    sensor_bsn = SENSORS[sensor]["bsn"]
    message = AdaptationCommand(source="/enactor", target=sensor_bsn, action="freq=5.0")
    persist_log.publish_adaptation(message)


@then(parsers.parse("the adaptation command should be recorded in the system log even though {sensor} cannot receive it"))
def adaptation_recorded_despite_failure(bdd, sensor, persist_log):
    """Mirrors ROS1's then_adaptation_recorded_despite_failure: logger.py persists an AdaptationCommand as soon as it
    arrives on log_adapt, before any delivery, so the unroutable sensor doesn't matter. Uses persist_log's since-index
    (persist_pub is VOLATILE) and filters source == "/enactor", which the real enactor's traffic ("enactor") never uses."""
    sensor_node = SENSORS[sensor]["node"]
    sensor_bsn = SENSORS[sensor]["bsn"]
    try:
        record = persist_log.wait_for_record(
            target=sensor_bsn, msg_type="AdaptationCommand", source="/enactor",
            since_index=bdd.persist_since_index, timeout=10.0,
        )
        assert record is not None, (
            f"No new Persist record (type='AdaptationCommand', "
            f"target='{sensor_bsn}') appeared on /persist after this "
            f"scenario's own command, even though {sensor_node} was "
            f"disconnected from {PARAM_ADAPTER_NODE}. logger.py should "
            f"persist an AdaptationCommand received on log_adapt "
            f"regardless of whether param_adapter can route it onward."
        )
    finally:
        # Restore the sensor's registration so this scenario's precondition
        # doesn't leak into whatever runs after it - mirrors ROS1's own
        # cleanup in then_adaptation_recorded_despite_failure's finally.
        if getattr(bdd, "effector_disconnected", None) == sensor_node:
            _set_effector_connection(sensor_node, True)
            bdd.effector_disconnected = None


def _wait_for_sensor_reading(sensor, timeout):
    if not rclpy.ok():
        rclpy.init()
    node = Node("bdd_sensor_ready")
    messages = []
    node.create_subscription(SensorData, sensor_topic(sensor), messages.append, 10)
    try:
        deadline = time.monotonic() + timeout
        while not messages and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert messages, f"Sensor not ready before disconnection: {sensor_topic(sensor)}"
    finally:
        node.destroy_node()


def _observe_sensor_rate(sensor):
    node = Node('sampling_rate_observer')
    try:
        def subscribe(callback):
            sub = node.create_subscription(SensorData, sensor_topic(sensor), callback, 200)
            return lambda: node.destroy_subscription(sub)
        return observe_rate(subscribe, lambda: rclpy.spin_once(node, timeout_sec=0.02), time.monotonic)
    finally:
        node.destroy_node()


@given(parsers.parse('the current publication rate of {sensor} is measured'))
def measure_initial_rate(bdd, sensor):
    bdd.observed_initial_rate = _observe_sensor_rate(sensor)


@then(parsers.parse('the observed publication rate of {sensor} should increase'))
def assert_sensor_rate_increased(bdd, sensor):
    try:
        after = _observe_sensor_rate(sensor)
        assert_rate_changed(bdd.observed_initial_rate, after, 'increase')
    finally:
        bdd.fail_stream.stop()


@then(parsers.parse('the observed publication rate of {sensor} should decrease'))
def assert_sensor_rate_decreased(bdd, sensor):
    after = _observe_sensor_rate(sensor)
    assert_rate_changed(bdd.observed_elevated_rate, after, 'decrease')
