from __future__ import annotations

from typing import Any

from cyclonedds.pub import DataWriter
from cyclonedds.topic import Topic

from . import _runtime, _wire
from .logging import Logger
from .qos import QoSProfile, to_dds_qos, warn_if_incompatible
from .serialization import serialize_message


class Publisher:
    """Create with :meth:`rclpy_lite.rclpy.node.Node.create_publisher`."""

    def __init__(
        self,
        msg_type: type,
        topic: str,
        qos_profile: QoSProfile | int,
        logger: Logger,
        prefix: str = "rt",
        user_data: bytes = b"",
    ) -> None:
        self.msg_type = msg_type
        self.topic_name = topic
        self._logger = logger
        participant = _runtime.participant()
        self._writer = DataWriter(
            participant,
            Topic(participant, prefix + topic, _wire.wire_type(msg_type, for_service=prefix in ("rq", "rr"))),
            qos=to_dds_qos(qos_profile, _wire.type_hash_user_data(msg_type) + user_data),
        )

    def publish(self, msg: Any) -> None:
        self._publish(msg)

    def _publish(self, msg: Any, request_id: bytes = b"") -> None:
        """Services put a ``request_id`` of 16 bytes between the CDR header and the fields."""
        if not isinstance(msg, self.msg_type):
            raise TypeError(f"Expected {self.msg_type.__name__}, got {type(msg).__name__}")
        data = serialize_message(msg)
        self._writer.write(self._writer.data_type(data[:4] + request_id + data[4:]))

    def destroy(self) -> None:
        del self._writer

    def _take(self) -> None:
        """Called while spinning, like for subscriptions and timers; never has a callback."""
        status = self._writer.get_offered_incompatible_qos_status()
        warn_if_incompatible(status, self.topic_name, self._logger)
