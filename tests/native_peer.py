"""A peer using only cyclonedds, run as a separate process by test_pubsub.py.

Its hand-written type is the one that was checked against a real ROS 2 node.
Echoes every string received on rt/ping to rt/pong.
"""

import sys
import time
from dataclasses import dataclass

from cyclonedds.domain import DomainParticipant
from cyclonedds.idl import IdlStruct
from cyclonedds.pub import DataWriter
from cyclonedds.qos import Policy, Qos
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic


@dataclass
class String_(IdlStruct, typename="std_msgs::msg::dds_::String_"):
    data: str


participant = DomainParticipant(int(sys.argv[1]))
reliable = Qos(Policy.Reliability.Reliable(1_000_000_000))
writer = DataWriter(participant, Topic(participant, "rt/pong", String_), qos=reliable)
reader = DataReader(participant, Topic(participant, "rt/ping", String_), qos=reliable)

deadline = time.monotonic() + 30
while time.monotonic() < deadline:
    for sample in reader.take(10):
        if isinstance(sample, String_):
            writer.write(String_(data="echo " + sample.data))
    time.sleep(0.01)
