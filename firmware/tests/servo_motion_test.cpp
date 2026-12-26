/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "fake_scs_servo_port.h"
#include <stackchan/motion/scs_servo.h>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace {

using stackchan::motion::makePitchServoConfig;
using stackchan::motion::makeYawServoConfig;
using stackchan::motion::ScsServo;
using stackchan::motion::ServoConfig_t;

constexpr int kTickMs = 20;

// Raw positions at the default zero positions: 0.3125 degrees a step
constexpr int kYawZeroRaw   = 460;
constexpr int kPitchRaw2_5  = 628;
constexpr int kPitchRaw45   = 764;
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
    TestServo(const ServoConfig_t& config, FakeScsServoPort& port) : ScsServo(config, port), _fake(port)
    {
        init();
        run(5);
    }

    using ScsServo::set_angle_impl;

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
        yaw.set_angle_impl(angle);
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
