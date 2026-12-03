// SPDX-FileCopyrightText: 2026 WIM Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

namespace plem::core {

/**
 * @brief Why the tool wrench is valid this cycle, or why it is not. The
 *        values are wire-stable: a consumer may mirror them one to one.
 */
enum class ToolWrenchState : uint8_t {
    NO_SENSOR = 0,       ///< nothing pushes a wrench (no sensor on this robot)
    OK = 1,              ///< the six values are valid
    STARTING = 2,        ///< the sensor's start-up procedure is still running
    NOT_RESPONDING = 3,  ///< no answer, or start-up failed
    FROZEN = 4,          ///< the values stopped updating
    NO_RELAY = 5,        ///< the robot carries no signal from the sensor
    OUT_OF_RANGE = 6,    ///< a reading passed the measurement range (it may have folded)
    OVER_RATED = 7,      ///< the combined load is above the rating
    STALE = 8,           ///< the consumer got no fresh push in time
    ZEROING = 9,         ///< a zero command is in flight — the reference is moving
};

}  // namespace plem::core
