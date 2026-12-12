from __future__ import annotations

from typing import Any, Callable

from cyclonedds.core import InstanceState, ReadCondition, SampleState, ViewState
from cyclonedds.internal import InvalidSample
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic

from . import _wire
from .exceptions import InvalidHandle
from .logging import RcutilsLogger
from .qos import QoSProfile, policy_name, to_dds_qos
from .serialization import deserialize_message


class Subscription:
    """Create with :meth:`rclpy_compat.node.Node.create_subscription`."""

    def __init__(
        self,
        dds_topic: Topic,
        msg_type: type,
        topic: str,
        callback: Callable[[Any], None],
        qos: QoSProfile,
        raw: bool,
        logger: RcutilsLogger,
    ) -> None:
        self.msg_type = msg_type
        self.topic = topic
        self.callback = callback
        self.qos_profile = qos
        self.raw = raw
        self._logger = logger
        self._reader: DataReader | None = DataReader(
            dds_topic.participant,
            dds_topic,
            qos=to_dds_qos(qos, _wire.type_hash_user_data(msg_type)),
        )
        # A read condition stays triggered for as long as samples are queued,
        # unlike the "data available" status, which the first take() resets.
        self._condition: ReadCondition | None = ReadCondition(
            self._reader, SampleState.Any | ViewState.Any | InstanceState.Any
        )

    @property
    def topic_name(self) -> str:
        return self.topic

    def get_publisher_count(self) -> int:
        reader = self._reader
        if reader is None:
            raise InvalidHandle(f"Subscription on {self.topic!r} was destroyed")
        return reader.get_subscription_matched_status().current_count

    def destroy(self) -> None:
        self._condition = None
        self._reader = None

    def _take(self) -> Callable[[], None] | None:
        """Take the next message, returning the bound callback to run for it."""
        while (reader := self._reader) is not None:
            samples = reader.take(1)
            if not samples:
                return None
            if isinstance(samples[0], InvalidSample):
                continue  # a publisher went away; carries no data
            data = samples[0].data
            if self.raw:
                return lambda: self.callback(data)
            try:
                msg = deserialize_message(data, self.msg_type)
            except Exception as error:
                self._logger.error(
                    f"Dropped a message on '{self.topic}' that is not a valid "
                    f"{self.msg_type.__ros_type__}: {error!r}"
                )
                continue
            return lambda: self.callback(msg)
        return None

    def _check_qos(self) -> None:
        reader = self._reader
        if reader is None:
            return
        status = reader.get_requested_incompatible_qos_status()
        if status.total_count_change > 0:
            self._logger.warning(
                f"New publisher discovered on topic '{self.topic}', offering incompatible "
                "QoS. No messages will be received from it. "
                f"Last incompatible policy: {policy_name(status.last_policy_id)}"
            )
