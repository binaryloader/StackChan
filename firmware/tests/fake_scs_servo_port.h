/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <stackchan/motion/scs_servo.h>
#include <algorithm>
#include <climits>
#include <string>
#include <vector>

/**
 * @brief One servo on a fake bus. The head reaches the position it was sent before the next tick, unless
 *        something blocks it: then it stays at the block and draws a stall current.
 *
 */
class FakeScsServoPort : public stackchan::motion::ScsServoPort {
public:
    static constexpr int kStallCurrent = 500;

    explicit FakeScsServoPort(int initialRawPos) : rawPos(initialRawPos), _goal(initialRawPos)
    {
    }

    uint32_t now = 1000;
    int rawPos;
    int blockedAbove = INT_MAX;
    int blockedBelow = INT_MIN;
    bool readFails   = false;
    bool torque      = false;
    int zeroPos      = -1;
    std::vector<int> writes;

    void advance(uint32_t ms)
    {
        now += ms;
        rawPos = std::clamp(_goal, blockedBelow, blockedAbove);
    }

    uint32_t millis() override
    {
        return now;
    }

    void writePos(int, int position) override
    {
        writes.push_back(position);
        _goal = position;
    }

    void writePwm(int, int) override
    {
    }

    void switchMode(int, uint8_t) override
    {
    }

    void enableTorque(int, bool enabled) override
    {
        torque = enabled;
    }

    int readPos(int) override
    {
        return readFails ? -1 : rawPos;
    }

    int readMove(int) override
    {
        return 0;
    }

    int readTorqueEnable(int) override
    {
        return torque ? 1 : 0;
    }

    bool readFeedback(int, stackchan::motion::ScsServoFeedback& state) override
    {
        if (readFails) {
            return false;
        }
        state.rawPos  = rawPos;
        state.current = rawPos == _goal ? 0 : kStallCurrent;
        state.load    = 0;
        return true;
    }

    int loadZeroPos(const std::string&, const std::string&) override
    {
        return zeroPos;
    }

    void saveZeroPos(const std::string&, const std::string&, int value) override
    {
        zeroPos = value;
    }

private:
    int _goal;
};
