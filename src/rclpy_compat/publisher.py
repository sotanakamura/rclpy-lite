from __future__ import annotations

from typing import Any

from cyclonedds.pub import DataWriter
from cyclonedds.topic import Topic

from . import _wire
from .exceptions import InvalidHandle
from .logging import RcutilsLogger
from .qos import QoSProfile, policy_name, to_dds_qos
from .serialization import serialize_message


class Publisher:
    """Create with :meth:`rclpy_compat.node.Node.create_publisher`."""

    def __init__(
        self, dds_topic: Topic, msg_type: type, topic: str, qos: QoSProfile, logger: RcutilsLogger
    ) -> None:
        self.msg_type = msg_type
        self.topic = topic
        self.qos_profile = qos
        self._logger = logger
        self._writer: DataWriter | None = DataWriter(
            dds_topic.participant,
            dds_topic,
            qos=to_dds_qos(qos, _wire.type_hash_user_data(msg_type)),
        )

    @property
    def topic_name(self) -> str:
        return self.topic

    def publish(self, msg: Any) -> None:
        """Send a message, or ``bytes`` holding an already serialized one."""
        if isinstance(msg, self.msg_type):
            data = serialize_message(msg)
        elif isinstance(msg, bytes):
            data = msg
        else:
            raise TypeError(f"Expected {self.msg_type.__name__}, got {type(msg).__name__}")
        writer = self._require_writer()
        writer.write(writer.data_type(data))

    def get_subscription_count(self) -> int:
        return self._require_writer().get_publication_matched_status().current_count

    def destroy(self) -> None:
        self._writer = None

    def _require_writer(self) -> DataWriter:
        writer = self._writer
        if writer is None:
            raise InvalidHandle(f"Publisher on {self.topic!r} was destroyed")
        return writer

    def _check_qos(self) -> None:
        writer = self._writer
        if writer is None:
            return
        status = writer.get_offered_incompatible_qos_status()
        if status.total_count_change > 0:
            self._logger.warning(
                f"New subscription discovered on topic '{self.topic}', requesting incompatible "
                "QoS. No messages will be sent to it. "
                f"Last incompatible policy: {policy_name(status.last_policy_id)}"
            )
