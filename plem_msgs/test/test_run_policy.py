# SPDX-FileCopyrightText: 2026 WIM Inc.
# SPDX-License-Identifier: Apache-2.0

"""The generated Python RunPolicy types: the outcome values and the wire round trip of default messages."""

import pytest
from plem_msgs.action import RunPolicy
from rclpy.serialization import deserialize_message, serialize_message


# The values are on the wire and in recordings: renumbering one breaks them silently.
def test_outcomes_keep_their_values_and_a_default_result_names_none():
    result = RunPolicy.Result
    outcomes = (
        result.FINISHED,
        result.REJECTED,
        result.STOPPED,
        result.BRAKED,
        result.CANCELED,
    )
    assert outcomes == (1, 2, 3, 4, 5)
    assert result().outcome == 0


@pytest.mark.parametrize("cls", [RunPolicy.Goal, RunPolicy.Result, RunPolicy.Feedback])
def test_default_message_serializes(cls):
    msg = cls()
    assert deserialize_message(serialize_message(msg), cls) == msg
