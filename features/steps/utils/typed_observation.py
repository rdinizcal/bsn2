"""Read the existing published SensorData and TargetSystemData with rclpy."""

import time
from contextlib import contextmanager

import rclpy
from bsn_interfaces.msg import SensorData, TargetSystemData
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict

from utils.interface_map import TARGET_SYSTEM_TOPIC
from utils.observations import observe
from utils.reading_oracles import MissingObservation, require_readings, stamp_ns


class ReadingObserver:
    def __init__(self, node, executor, sensor_topic):
        self.node = node
        self.executor = executor
        self.sensor_topic = sensor_topic
        self.rows = {"sensor": [], "hub": []}
        self.sensor = node.create_subscription(SensorData, sensor_topic, self._receive_sensor, 10)
        self.hub = node.create_subscription(TargetSystemData, TARGET_SYSTEM_TOPIC, self._receive_hub, 10)

    def _receive_sensor(self, message):
        self.rows["sensor"].append(message_to_ordereddict(message))

    def _receive_hub(self, message):
        self.rows["hub"].append(message_to_ordereddict(message))

    def wait_for_matches(self, purpose, require_hub):
        subscriptions = {"sensor": self.sensor}
        if require_hub:
            subscriptions["hub"] = self.hub
        started = time.monotonic()
        deadline = started + 8.0
        matched = {name: sub.get_publisher_count() for name, sub in subscriptions.items()}
        while not all(matched.values()) and (remaining := deadline - time.monotonic()) > 0:
            self.executor.spin_once(timeout_sec=min(remaining, 0.1))
            matched = {name: sub.get_publisher_count() for name, sub in subscriptions.items()}
        publishers = {
            topic: [f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                    for info in self.node.get_publishers_info_by_topic(topic)]
            for topic in (self.sensor_topic, TARGET_SYSTEM_TOPIC)
        }
        observe("discovery", purpose=purpose, matched=matched, publishers=publishers,
                duration_s=time.monotonic() - started)
        if not all(matched.values()):
            raise MissingObservation(f"ROS discovery did not match the required publishers: {matched}")

    def capture(self, duration_s, purpose, *, require_hub=True):
        """Use a shared monotonic deadline and preserve both typed message streams."""
        self.wait_for_matches(purpose, require_hub)
        started = time.monotonic()
        ros_start_ns = self.node.get_clock().now().nanoseconds
        self.rows = {"sensor": [], "hub": []}
        deadline = started + duration_s
        while (remaining := deadline - time.monotonic()) > 0:
            self.executor.spin_once(timeout_sec=remaining)
        rows = self.rows
        # Queued messages can predate the window, especially at hub shutdown.
        # Preserve them as input evidence but exclude them from the predicate.
        current = {
            stream: [row for row in messages if stamp_ns(row) >= ros_start_ns
                     or (stream == "hub" and stamp_ns(row) <= 0)]
            for stream, messages in rows.items()
        }
        observe("typed_capture", purpose=purpose, sensor_topic=self.sensor_topic,
                target_topic=TARGET_SYSTEM_TOPIC, ros_start_ns=ros_start_ns,
                requested_s=duration_s, duration_s=time.monotonic() - started,
                sensor_publishers=self.node.count_publishers(self.sensor_topic),
                hub_publishers=self.node.count_publishers(TARGET_SYSTEM_TOPIC),
                rows=rows, eligible_counts={name: len(messages) for name, messages in current.items()})
        return current

    def positive_control(self, sensor_type):
        window = self.capture(3.0, "before_hub_loss")
        require_readings(window, sensor_type)
        if not window["hub"]:
            raise MissingObservation("No live hub output in the positive control before hub loss")


@contextmanager
def reading_observer(sensor_topic):
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("bsn_reading_observer", context=context, enable_rosout=False)
        executor = SingleThreadedExecutor(context=context)
        try:
            executor.add_node(node)
            yield ReadingObserver(node, executor, sensor_topic)
        finally:
            executor.shutdown()
            node.destroy_node()
    finally:
        context.try_shutdown()
