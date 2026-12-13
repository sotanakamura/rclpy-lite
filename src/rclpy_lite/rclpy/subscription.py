from __future__ import annotations

from typing import Any, Callable

from cyclonedds.core import InstanceState, ReadCondition, SampleState, ViewState, WaitSet
from cyclonedds.internal import InvalidSample
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic

from . import _runtime, _wire
from .logging import Logger
from .qos import QoSProfile, to_dds_qos, warn_if_incompatible
from .serialization import deserialize_message


class Subscription:
    """Create with :meth:`rclpy_lite.rclpy.node.Node.create_subscription`."""

    def __init__(
        self,
        msg_type: type,
        topic: str,
        callback: Callable[[Any], Any],
        qos_profile: QoSProfile | int,
        logger: Logger,
        waitset: WaitSet,
        prefix: str = "rt",
        user_data: bytes = b"",
    ) -> None:
        self.msg_type = msg_type
        self.topic_name = topic
        self.callback = callback
        self._logger = logger
        participant = _runtime.participant()
        self._reader = DataReader(
            participant,
            Topic(participant, prefix + topic, _wire.wire_type(msg_type, for_service=prefix in ("rq", "rr"))),
            qos=to_dds_qos(qos_profile, _wire.type_hash_user_data(msg_type) + user_data),
        )
        # Wakes up the wait set for as long as there are messages to take.
        self._condition = ReadCondition(
            self._reader, SampleState.Any | ViewState.Any | InstanceState.Any
        )
        self._waitset = waitset
        waitset.attach(self._condition)

    def destroy(self) -> None:
        self._waitset.detach(self._condition)
        del self._waitset, self._condition, self._reader

    def _take(self) -> Callable[[], Any] | None:
        """Take the next message and return the call to make for it."""
        status = self._reader.get_requested_incompatible_qos_status()
        warn_if_incompatible(status, self.topic_name, self._logger)
        for sample in iter(lambda: self._reader.take(1), []):
            if isinstance(sample[0], InvalidSample):
                continue  # a publisher went away; carries no data
            try:
                return self._callback_for(sample[0])
            except Exception as error:
                self._logger.error(f"Dropped a message on '{self.topic_name}': {error!r}")
        return None

    def _callback_for(self, sample: Any) -> Callable[[], Any]:
        msg = deserialize_message(sample.data, self.msg_type)
        return lambda: self.callback(msg)
