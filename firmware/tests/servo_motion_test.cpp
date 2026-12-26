/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "fake_scs_servo_port.h"
#include <stackchan/motion/pitch_limit.h>
#include <stackchan/motion/scs_servo.h>
#include <algorithm>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace {

using stackchan::motion::limitPitchAngle;
using stackchan::motion::makePitchServoConfig;
using stackchan::motion::makeYawServoConfig;
using stackchan::motion::ScsServo;
using stackchan::motion::ServoConfig_t;

constexpr int kTickMs = 20;

// Raw positions at the default zero positions: 0.3125 degrees a step
constexpr int kYawZeroRaw   = 460;
constexpr int kPitchZeroRaw = 620;
constexpr int kPitchRaw2_5  = 628;
constexpr int kPitchRaw5    = 636;
constexpr int kPitchRaw40   = 748;
constexpr int kPitchRaw45   = 764;
constexpr int kPitchRaw85   = 892;
constexpr int kPitchRaw87_5 = 900;

void expectEqual(int actual, int expected, const std::string& label)
{
    if (actual != expected) {
        std::cerr << label << ": expected " << expected << ", got " << actual << '\n';
        std::exit(1);
    }
}

void expectTrue(bool condition, const std::string& label)
{
    if (!condition) {
        std::cerr << label << '\n';
        std::exit(1);
    }
}

/**
 * @brief The servo of the firmware on a fake port
 *
 */
class TestServo : public ScsServo {
public:
    TestServo(const ServoConfig_t& config, FakeScsServoPort& port, int settleTicks = 5)
        : ScsServo(config, port), _fake(port)
    {
        init();
        run(settleTicks);
    }

    using ScsServo::apply_angle;

    void run(int ticks = 400)
    {
        for (int i = 0; i < ticks; i++) {
            _fake.advance(kTickMs);
            update();
        }
    }

private:
    FakeScsServoPort& _fake;
};

// More than the default spring moves in its first ticks from a rest
constexpr int kMaxStepRaw = 8;

int pitchRaw(int angle)
{
    return kPitchZeroRaw + angle * 16 / 5 / 10;
}

int yawRaw(int angle)
{
    return kYawZeroRaw + angle * 16 / 5 / 10;
}

void testYawMotionUnchanged()
{
    expectEqual(makeYawServoConfig().angleLimit.x, -1280, "yaw lower limit");
    expectEqual(makeYawServoConfig().angleLimit.y, 1280, "yaw upper limit");
    expectEqual(makeYawServoConfig().rawPosLimit.x, 0, "yaw lower raw limit");
    expectEqual(makeYawServoConfig().rawPosLimit.y, 1000, "yaw upper raw limit");

    // Targets
    const std::vector<std::pair<int, int>> targets = {
        {0, 0}, {-100, -100}, {1280, 1280}, {1290, 1280}, {-1280, -1280}, {-1290, -1280}};
    for (auto [target, reached] : targets) {
        FakeScsServoPort port(yawRaw(300));
        TestServo yaw(makeYawServoConfig(), port);
        yaw.move(target);
        yaw.run();
        expectEqual(port.writes.back(), yawRaw(reached), "yaw target " + std::to_string(target));
    }

    // An angle on the way is written as it is, also past the limit of the target
    for (int angle : {0, -100, 1280, 1300, -1300}) {
        FakeScsServoPort port(yawRaw(0));
        TestServo yaw(makeYawServoConfig(), port);
        yaw.apply_angle(static_cast<float>(angle));
        expectEqual(port.writes.back(), yawRaw(angle), "yaw on the way " + std::to_string(angle));
    }

    // A whole movement that overshoots writes what the spring says, one position a tick
    FakeScsServoPort port(yawRaw(0));
    TestServo yaw(makeYawServoConfig(), port);
    uitk::AnimateValue spring;
    spring.teleport(0);
    spring.updateWithDelta(0.02f);
    spring.springOptions().stiffness = 170.0f;
    spring.springOptions().damping   = 5.0f;
    spring                           = 1280;

    port.writes.clear();
    yaw.moveWithSpringParams(1280, 170.0f, 5.0f);
    int highest = 0;
    for (int i = 0; i < 100; i++) {
        yaw.run(1);
        spring.updateWithDelta(0.02f);
        const int expected = std::clamp(yawRaw(static_cast<int>(spring.directValue())), 0, 1000);
        expectEqual(static_cast<int>(port.writes.size()), i + 1, "yaw writes after tick " + std::to_string(i));
        expectEqual(port.writes.back(), expected, "yaw overshoot tick " + std::to_string(i));
        highest = std::max(highest, port.writes.back());
    }
    expectTrue(highest > yawRaw(1300), "yaw movement does not overshoot");

    // Yaw keeps being written while its angle cannot be calculated: holding is for pitch
    port.writes.clear();
    yaw.moveWithSpringParams(0, 0.0f, 26.0f);
    yaw.run(10);
    expectEqual(static_cast<int>(port.writes.size()), 10, "yaw writes of a spring without stiffness");
}

void expectWithinPitchLimit(const std::vector<int>& writes, const std::string& label)
{
    for (int raw : writes) {
        expectTrue(raw >= kPitchRaw5 && raw <= kPitchRaw85, label + ": wrote raw " + std::to_string(raw));
    }
}

/**
 * @brief Command a target from 45 degrees and check where the servo ends and that it never leaves 5-85 degrees
 *
 */
void expectPitchTarget(int target, int reachedRaw)
{
    const std::string label = "pitch target " + std::to_string(target);

    FakeScsServoPort port(kPitchRaw45);
    TestServo pitch(makePitchServoConfig(), port);
    pitch.move(target);
    pitch.run();
    expectEqual(port.writes.back(), reachedRaw, label);
    expectWithinPitchLimit(port.writes, label);
}

void testPitchLimitLow()
{
    expectEqual(limitPitchAngle(50.0f).value_or(-1), 50, "limit 5 degrees");
    expectEqual(limitPitchAngle(49.0f).value_or(-1), 50, "limit 4.9 degrees");
    expectEqual(limitPitchAngle(0.0f).value_or(-1), 50, "limit 0 degrees");
    expectEqual(limitPitchAngle(-900.0f).value_or(-1), 50, "limit -90 degrees");
    expectEqual(limitPitchAngle(51.0f).value_or(-1), 51, "limit 5.1 degrees");

    for (int target : {50, 49, 0, -900}) {
        expectPitchTarget(target, kPitchRaw5);
    }
    expectPitchTarget(60, pitchRaw(60));
}

void testPitchLimitHigh()
{
    expectEqual(limitPitchAngle(850.0f).value_or(-1), 850, "limit 85 degrees");
    expectEqual(limitPitchAngle(851.0f).value_or(-1), 850, "limit 85.1 degrees");
    expectEqual(limitPitchAngle(900.0f).value_or(-1), 850, "limit 90 degrees");
    expectEqual(limitPitchAngle(849.0f).value_or(-1), 849, "limit 84.9 degrees");

    for (int target : {850, 851, 900, 3600}) {
        expectPitchTarget(target, kPitchRaw85);
    }
    expectPitchTarget(840, pitchRaw(840));
}

void testPitchLimitOvershoot()
{
    // The spring of a BLE command swings from 5 degrees to 118 degrees on its way to 85, and back below 5
    struct Case {
        int from;
        int to;
        int limitRaw;
    };
    for (const Case& c : {Case{50, 850, kPitchRaw85}, Case{850, 50, kPitchRaw5}}) {
        const std::string label = "overshoot to " + std::to_string(c.to);

        FakeScsServoPort port(pitchRaw(c.from));
        TestServo pitch(makePitchServoConfig(), port);
        port.writes.clear();
        pitch.moveWithSpringParams(c.to, 170.0f, 5.0f);

        // The first peak comes after a quarter of a second
        pitch.run(12);
        expectEqual(port.writes.back(), c.limitRaw, label + ": position past the target");
        pitch.run();
        expectEqual(port.writes.back(), c.limitRaw, label + ": position at rest");
        expectWithinPitchLimit(port.writes, label);
    }

    // A target inside the limit, passed on the way
    FakeScsServoPort port(kPitchRaw45);
    TestServo pitch(makePitchServoConfig(), port);
    pitch.setAutoAngleSyncEnabled(false);
    pitch.moveWithSpeed(800, 1000);
    pitch.run(4);
    pitch.moveWithSpeed(850, 100);
    pitch.run();
    expectEqual(port.writes.back(), kPitchRaw85, "speed carried over: position at rest");
    expectWithinPitchLimit(port.writes, "speed carried over");

    for (float angle : {849.9f, 850.1f, 1187.5f}) {
        pitch.apply_angle(angle);
        expectEqual(port.writes.back(), pitchRaw(std::min(static_cast<int>(angle), 850)), "on the way, high");
    }
    for (float angle : {49.9f, -0.5f, -380.0f}) {
        pitch.apply_angle(angle);
        expectEqual(port.writes.back(), kPitchRaw5, "on the way, low");
    }
}

void testPitchInvalidInput()
{
    constexpr float kNan      = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInfinity = std::numeric_limits<float>::infinity();

    // The first floats beyond the int32 range, and values far beyond it
    const std::vector<float> invalid = {kNan,           kInfinity, -kInfinity, 2147483648.0f,
                                        -2147483904.0f, 1e20f,     -1e20f};
    for (float angle : invalid) {
        const std::string label = "invalid angle " + std::to_string(angle);
        expectTrue(!limitPitchAngle(angle).has_value(), label + ": not refused");

        FakeScsServoPort port(kPitchRaw45);
        TestServo pitch(makePitchServoConfig(), port);
        expectEqual(port.writes.back(), kPitchRaw45, label + ": position before");
        port.writes.clear();
        for (int i = 0; i < 20; i++) {
            port.advance(kTickMs);
            pitch.apply_angle(angle);
        }
        expectTrue(port.writes.empty(), label + ": wrote a position");
        expectEqual(port.rawPos, kPitchRaw45, label + ": head position");
    }

    // The last floats inside the int32 range are angles like any other
    expectEqual(limitPitchAngle(2147483520.0f).value_or(-1), 850, "highest int32 float");
    expectEqual(limitPitchAngle(-2147483648.0f).value_or(-1), 50, "lowest int32 float");

    // The command that causes it: a spring without stiffness
    for (bool sync : {true, false}) {
        FakeScsServoPort port(kPitchRaw45);
        TestServo pitch(makePitchServoConfig(), port);
        pitch.setAutoAngleSyncEnabled(sync);
        port.torque = true;
        port.writes.clear();
        pitch.moveWithSpringParams(600, 0.0f, 26.0f);
        pitch.run();
        expectTrue(port.writes.empty(), "spring without stiffness: wrote a position");
        expectTrue(port.torque, "spring without stiffness: released the torque");
    }

    // A spring that breaks on the way: the servo stays where it got, also when the command came twice
    {
        FakeScsServoPort port(kPitchRaw45);
        TestServo pitch(makePitchServoConfig(), port);
        pitch.moveWithSpringParams(850, 1.0f, 100.0f);
        pitch.moveWithSpringParams(850, 1.0f, 100.0f);
        pitch.run(100);
        const size_t writes = port.writes.size();
        expectTrue(writes < 100, "overdamped spring: does not break");
        pitch.run();
        expectEqual(static_cast<int>(port.writes.size()), static_cast<int>(writes), "overdamped spring: writes");
    }

    // Nothing to stay at before the first write
    FakeScsServoPort port(kPitchRaw45);
    port.now = 0;
    TestServo pitch(makePitchServoConfig(), port, 0);
    port.now          = 1000;
    port.blockedAbove = kPitchRaw2_5;
    for (int i = 0; i < 20; i++) {
        port.advance(kTickMs);
        pitch.apply_angle(kNan);
    }
    expectTrue(port.writes.empty(), "invalid angle before the first write: wrote a position");
}

void testPitchInvalidInputStall()
{
    for (bool sync : {true, false}) {
        const std::string label = sync ? "sync" : "no sync";

        FakeScsServoPort port(kPitchRaw45);
        TestServo pitch(makePitchServoConfig(), port);
        pitch.setAutoAngleSyncEnabled(sync);
        expectEqual(port.writes.back(), kPitchRaw45, label + ": position before");

        // The head is stuck at 40 degrees while the servo keeps pushing towards 45
        port.blockedAbove = kPitchRaw40;
        port.writes.clear();
        pitch.moveWithSpringParams(600, 0.0f, 26.0f);

        // Three samples, 50 ms apart at least, confirm a stall
        pitch.run(6);
        expectTrue(port.writes.empty(), label + ": wrote a position before the stall was confirmed");
        pitch.run(4);
        expectEqual(static_cast<int>(port.writes.size()), 1, label + ": writes when the stall is confirmed");
        expectEqual(port.writes.back(), kPitchRaw40, label + ": position when the stall is confirmed");
        pitch.run();
        for (int raw : port.writes) {
            expectEqual(raw, kPitchRaw40, label + ": position after the stall");
        }
    }
}

/**
 * @brief Break the spring from 45 degrees on, command a target with the default spring and check that it gets there
 *
 */
void expectPitchRecovery(float stiffness, float damping, int ticks, int target, bool sync, bool readFails)
{
    const std::string label = "stiffness " + std::to_string(stiffness) + ", " + std::to_string(ticks) + " ticks, to " +
                              std::to_string(target) + (sync ? ", sync" : ", no sync") +
                              (readFails ? ", no position feedback" : "");

    FakeScsServoPort port(kPitchRaw45);
    TestServo pitch(makePitchServoConfig(), port);
    pitch.setAutoAngleSyncEnabled(sync);
    pitch.moveWithSpringParams(600, stiffness, damping);
    pitch.run(ticks);
    const int heldRaw = port.writes.back();
    port.readFails    = readFails;

    port.writes.clear();
    pitch.move(target);
    pitch.run();
    expectTrue(!port.writes.empty(), label + ": does not move");
    expectTrue(std::abs(port.writes.front() - heldRaw) <= kMaxStepRaw,
               label + ": jumps from " + std::to_string(heldRaw) + " to " + std::to_string(port.writes.front()));
    expectEqual(port.writes.back(), pitchRaw(target), label);
    expectWithinPitchLimit(port.writes, label);
}

void testPitchInvalidInputRecovery()
{
    for (bool sync : {true, false}) {
        for (int target : {600, 300}) {
            for (int ticks : {0, 1, 10, 5000}) {
                expectPitchRecovery(0.0f, 26.0f, ticks, target, sync, false);
                expectPitchRecovery(0.0f, 26.0f, ticks, target, sync, true);
            }
            // Damping below zero swings the angle beyond the int32 range after two seconds, still as a finite number
            expectPitchRecovery(170.0f, -20.0f, 150, target, sync, false);
            // An overdamped spring overflows after a second and a half. Its speed does so before its position:
            // the new command arrives at every tick around that moment.
            for (int ticks = 60; ticks < 100; ticks++) {
                expectPitchRecovery(1.0f, 100.0f, ticks, target, sync, false);
            }
        }

        // A stall during the hold blocks the way up and nothing else
        FakeScsServoPort port(kPitchRaw45);
        TestServo pitch(makePitchServoConfig(), port);
        pitch.setAutoAngleSyncEnabled(sync);
        port.blockedAbove = kPitchRaw40;
        pitch.moveWithSpringParams(600, 0.0f, 26.0f);
        pitch.run(20);
        expectEqual(port.writes.back(), kPitchRaw40, "stall during the hold");
        pitch.move(300);
        pitch.run();
        expectEqual(port.writes.back(), pitchRaw(300), "down after a stall during the hold");
        pitch.move(600);
        pitch.run();
        expectEqual(port.writes.back(), kPitchRaw40, "up after a stall during the hold");
    }
}

void testPitchAfterStall()
{
    struct Case {
        const char* name;
        int stuckRaw;
        bool blockedAbove;
    };
    for (const Case& c : {Case{"2.5", kPitchRaw2_5, true}, Case{"87.5", kPitchRaw87_5, false}}) {
        for (bool sync : {true, false}) {
            const std::string label = std::string("stalled at ") + c.name + (sync ? ", sync" : ", no sync");

            FakeScsServoPort port(c.stuckRaw);
            (c.blockedAbove ? port.blockedAbove : port.blockedBelow) = c.stuckRaw;
            TestServo pitch(makePitchServoConfig(), port);
            pitch.setAutoAngleSyncEnabled(sync);

            pitch.move(450);
            pitch.run();
            expectEqual(port.writes.back(), c.stuckRaw, label + ": position after the stall");

            // The way is free again, but the firmware does not know
            port.blockedAbove = INT_MAX;
            port.blockedBelow = INT_MIN;
            for (int target : {450, c.blockedAbove ? 900 : 0, 450}) {
                port.writes.clear();
                pitch.move(target);
                pitch.run();
                expectTrue(!port.writes.empty(), label + ": no write for a command after the stall");
                for (int raw : port.writes) {
                    expectEqual(raw, c.stuckRaw, label + ": command after the stall");
                }
            }

            pitch.resetZeroCalibration();
            pitch.move(450);
            pitch.run();
            expectEqual(port.writes.back(), kPitchRaw45, label + ": command after the calibration");
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    const std::map<std::string, std::function<void()>> tests = {
        {"servo_yaw_motion_unchanged", testYawMotionUnchanged},
        {"servo_pitch_limit_low", testPitchLimitLow},
        {"servo_pitch_limit_high", testPitchLimitHigh},
        {"servo_pitch_limit_overshoot", testPitchLimitOvershoot},
        {"servo_pitch_limit_invalid_input", testPitchInvalidInput},
        {"servo_pitch_limit_invalid_input_stall", testPitchInvalidInputStall},
        {"servo_pitch_limit_invalid_input_recovery", testPitchInvalidInputRecovery},
        {"servo_pitch_limit_after_stall", testPitchAfterStall},
    };

    const auto test = tests.find(argc > 1 ? argv[1] : "");
    if (test == tests.end()) {
        std::cerr << "unknown test\n";
        return 2;
    }
    test->second();
    return 0;
}
