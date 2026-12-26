/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <optional>

namespace stackchan::motion {

// Range M5Stack recommends for the pitch servo, in tenths of a degree. Outside of it the servo can stall and
// take permanent damage.
inline constexpr int kPitchMinAngle = 50;
inline constexpr int kPitchMaxAngle = 850;

/**
 * @brief Limit an angle of the pitch servo, a target or one on the way, to the recommended range
 *
 * @param angle Tenths of a degree, as the animation calculates it: not converted to an integer before
 * @return The angle to send. Nothing when the angle is NaN, infinite or does not fit in an int32: such a value
 *         says nothing about where the head should go, so the caller must not send a position.
 */
std::optional<int> limitPitchAngle(float angle);

}  // namespace stackchan::motion
