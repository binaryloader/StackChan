/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include "drivers/FTServo_Arduino/src/SCSCL.h"
#include <stackchan/stackchan.h>
#include <stackchan/motion/scs_servo.h>
#include <mooncake_log.h>
#include <settings.h>

using namespace stackchan::motion;

static SCSCL _scs_bus;

class ScsBusPort : public ScsServoPort {
public:
    uint32_t millis() override
    {
        return GetHAL().millis();
    }

    void writePos(int id, int rawPos) override
    {
        _scs_bus.WritePos(id, rawPos, 20, 0);
    }

    void writePwm(int id, int pwm) override
    {
        _scs_bus.WritePWM(id, pwm);
    }

    void switchMode(int id, uint8_t mode) override
    {
        _scs_bus.SwitchMode(id, mode);
    }

    void enableTorque(int id, bool enabled) override
    {
        _scs_bus.EnableTorque(id, enabled ? 1 : 0);
    }

    int readPos(int id) override
    {
        return _scs_bus.ReadPos(id);
    }

    int readMove(int id) override
    {
        return _scs_bus.ReadMove(id);
    }

    int readTorqueEnable(int id) override
    {
        return _scs_bus.ReadToqueEnable(id);
    }

    bool readFeedback(int id, ScsServoFeedback& state) override
    {
        if (_scs_bus.FeedBack(id) < 0) {
            return false;
        }
        // -1 reads from the feedback just received
        state.rawPos  = _scs_bus.ReadPos(-1);
        state.current = _scs_bus.ReadCurrent(-1);
        state.load    = _scs_bus.ReadLoad(-1);
        return true;
    }

    int loadZeroPos(const std::string& ns, const std::string& key) override
    {
        Settings settings(ns, false);
        return settings.GetInt(key, -1);
    }

    void saveZeroPos(const std::string& ns, const std::string& key, int value) override
    {
        Settings settings(ns, true);
        settings.SetInt(key, value);
    }
};

static ScsBusPort _scs_bus_port;

void Hal::servo_init()
{
    mclog::tagInfo("HAL-Servo", "init");

    _scs_bus.begin(UART_NUM_1, 1000000, 6, 7);

    auto yaw_servo   = std::make_unique<ScsServo>(makeYawServoConfig(), _scs_bus_port);
    auto pitch_servo = std::make_unique<ScsServo>(makePitchServoConfig(), _scs_bus_port);
    auto motion      = std::make_unique<Motion>(std::move(yaw_servo), std::move(pitch_servo));
    motion->init();

    GetStackChan().attachMotion(std::move(motion));
}
