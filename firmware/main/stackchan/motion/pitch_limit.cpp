/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "pitch_limit.h"
#include <algorithm>
#include <cmath>

namespace stackchan::motion {

namespace {

// 2^31, the first float that does not fit in an int32. -2^31 does.
constexpr float kInt32End = 2147483648.0f;

}  // namespace

std::optional<int> limitPitchAngle(float angle)
{
    if (!std::isfinite(angle) || angle < -kInt32End || angle >= kInt32End) {
        return std::nullopt;
    }
    return std::clamp(static_cast<int>(angle), kPitchMinAngle, kPitchMaxAngle);
}

}  // namespace stackchan::motion
