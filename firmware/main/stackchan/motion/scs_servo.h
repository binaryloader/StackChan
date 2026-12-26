/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "pitch_limit.h"
#include "servo.h"
#include <mooncake_log.h>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

namespace stackchan::motion {

struct ServoConfig_t {
    int id             = -1;
    int defaultZeroPos = 0;
    uitk::Vector2i angleLimit;
    uitk::Vector2i rawPosLimit;
    std::string settingNs;
    std::string settingZeroPositionKey;
    bool enablePwmMode = false;
    bool enableStallProtection = false;
    bool enablePitchLimit = false;
};

/**
 * @brief Servo state sampled in one bus transaction
 *
 */
struct ScsServoFeedback {
    int rawPos  = 0;
    int current = 0;
    int load    = 0;
};

/**
 * @brief Everything ScsServo needs from the device: the servo bus, the clock and the stored zero position.
 *        The firmware implements it on the hardware, the host tests with a fake.
 *
 */
class ScsServoPort {
public:
    virtual ~ScsServoPort() = default;

    virtual uint32_t millis() = 0;

    virtual void writePos(int id, int rawPos)                  = 0;
    virtual void writePwm(int id, int pwm)                     = 0;
    virtual void switchMode(int id, uint8_t mode)              = 0;
    virtual void enableTorque(int id, bool enabled)            = 0;
    virtual int readPos(int id)                                = 0;
    virtual int readMove(int id)                               = 0;
    virtual int readTorqueEnable(int id)                       = 0;
    virtual bool readFeedback(int id, ScsServoFeedback& state) = 0;

    /**
     * @brief Stored zero position, -1 when there is none
     *
     */
    virtual int loadZeroPos(const std::string& ns, const std::string& key)             = 0;
    virtual void saveZeroPos(const std::string& ns, const std::string& key, int value) = 0;
};

inline ServoConfig_t makeYawServoConfig()
{
    ServoConfig_t yaw_servo_config;
    yaw_servo_config.id                     = 1;
    yaw_servo_config.defaultZeroPos         = 460;
    yaw_servo_config.angleLimit             = uitk::Vector2i(-1280, 1280);
    yaw_servo_config.rawPosLimit            = uitk::Vector2i(0, 1000);
    yaw_servo_config.settingNs              = "servo";
    yaw_servo_config.settingZeroPositionKey = "zero_pos_1";
    yaw_servo_config.enablePwmMode          = true;
    return yaw_servo_config;
}

inline ServoConfig_t makePitchServoConfig()
{
    ServoConfig_t pitch_servo_config;
    pitch_servo_config.id                     = 2;
    pitch_servo_config.defaultZeroPos         = 620;
    pitch_servo_config.angleLimit             = uitk::Vector2i(kPitchMinAngle, kPitchMaxAngle);
    pitch_servo_config.rawPosLimit            = uitk::Vector2i(0, 1000);
    pitch_servo_config.settingNs              = "servo";
    pitch_servo_config.settingZeroPositionKey = "zero_pos_2";
    pitch_servo_config.enableStallProtection  = true;
    pitch_servo_config.enablePitchLimit       = true;
    return pitch_servo_config;
}

class ScsServo : public Servo {
public:
    static inline const std::string _tag = "ScsServo";

    ScsServo(const ServoConfig_t& config, ScsServoPort& port)
        : _config(config), _port(port), _runtime_raw_pos_limit(config.rawPosLimit)
    {
    }

    void init() override
    {
        reset_runtime_limits();
        set_angle_limit(_config.angleLimit);
        get_zero_pos_from_nvs();
        Servo::init();
    }

    void get_zero_pos_from_nvs()
    {
        _zero_pos     = _config.defaultZeroPos;
        bool is_valid = false;

        {
            int nvs_zero_pos = _port.loadZeroPos(_config.settingNs, _config.settingZeroPositionKey);

            // Limit check
            if (nvs_zero_pos >= _config.rawPosLimit.x && nvs_zero_pos <= _config.rawPosLimit.y) {
                _zero_pos = nvs_zero_pos;
                is_valid  = true;
                mclog::tagInfo(_tag, "id: {} get zero pos: {} from settings", _config.id, _zero_pos);
            } else {
                is_valid = false;
                mclog::tagWarn(_tag, "id: {} get invalid zero pos: {} from settings", _config.id, nvs_zero_pos);
            }
        }

        if (!is_valid) {
            _zero_pos = _config.defaultZeroPos;
            mclog::tagInfo(_tag, "id: {} override zero pos to default: {}", _config.id, _zero_pos);

            _port.saveZeroPos(_config.settingNs, _config.settingZeroPositionKey, _zero_pos);
        }
    }

    void set_angle_impl(int angle) override
    {
        int mapped_angle = _zero_pos + angle * 16 / 5 / 10;  // 一步对应 0.3125度, 0.3125 = 5/16
        mapped_angle     = uitk::clamp(mapped_angle, _runtime_raw_pos_limit.x, _runtime_raw_pos_limit.y);

        // mclog::tagInfo(_tag, "id: {} mapped angle: {}", _id, mapped_angle);

        if (update_stall_protection(mapped_angle)) {
            return;
        }

        check_mode(Mode::Position);
        write_raw_pos(mapped_angle);
    }

    int getCurrentAngle() override
    {
        int current_pos = _port.readPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            int fallback_angle = _config.enablePitchLimit && !limitPitchAngle(_angle_anim.directValue())
                                     ? get_held_angle()
                                     : uitk::clamp(Servo::getCurrentAngle(), getAngleLimit().x, getAngleLimit().y);
            mclog::tagWarn(_tag, "id: {} ignore invalid current pos: {}, fallback angle: {}", _config.id, current_pos,
                           fallback_angle);
            return fallback_angle;
        }

        int angle = raw_pos_to_angle(current_pos);
        angle     = uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);
        // mclog::tagInfo(_tag, "id: {} current pos: {} angle: {}", _id, current_pos, angle);
        return angle;
    }

    bool is_moving_impl() override
    {
        int moving = _port.readMove(_config.id);
        // mclog::tagInfo(_tag, "id: {} moving: {}", _id, moving);
        return moving != 0;
    }

    void setTorqueEnabled(bool enabled) override
    {
        Servo::setTorqueEnabled(enabled);
        _port.enableTorque(_config.id, enabled);
        // mclog::tagInfo(_tag, "id: {} set torque: {}", _id, enabled);
    }

    bool getTorqueEnabled() override
    {
        int torque_enable = _port.readTorqueEnable(_config.id);
        // mclog::tagInfo(_tag, "id: {} torque enable: {}", _id, torque_enable);
        return torque_enable > 0;
    }

    void setCurrentAngleAsZero() override
    {
        int current_pos = _port.readPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            mclog::tagWarn(_tag, "id: {} ignore invalid zero calibration pos: {}, keep zero pos: {}", _config.id,
                           current_pos, _zero_pos);
            return;
        }

        _zero_pos = current_pos;
        reset_runtime_limits();

        _port.saveZeroPos(_config.settingNs, _config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void resetZeroCalibration() override
    {
        _zero_pos = _config.defaultZeroPos;
        reset_runtime_limits();

        _port.saveZeroPos(_config.settingNs, _config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void rotate(int velocity) override
    {
        velocity = uitk::clamp(velocity, -1000, 1000);

        if (!_config.enablePwmMode) {
            return;
        }

        int mapped_velocity = uitk::map_range(velocity, 0, 1000, 0, 1023);

        check_mode(Mode::PWM);
        _port.writePwm(_config.id, mapped_velocity);
    }

protected:
    void apply_angle(float angle) override
    {
        if (!_config.enablePitchLimit) {
            Servo::apply_angle(angle);
            return;
        }

        const auto limited_angle = limitPitchAngle(angle);
        if (!limited_angle) {
            if (_is_command_pending) {
                restart_motion(_angle_anim.end);
            } else {
                _is_motion_invalid = true;
            }
            hold_position();
            return;
        }
        set_angle_impl(*limited_angle);
    }

    /**
     * @brief The spring hands the position and the speed of the last movement on to the next one. When one of them
     *        cannot be calculated, so can nothing after it: the movement starts afresh instead.
     *
     */
    void update_angle_anim_target(int angle) override
    {
        if (!_config.enablePitchLimit) {
            Servo::update_angle_anim_target(angle);
            return;
        }

        const int target = uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);

        // Without the angle sync the spring ignores a target it already has, and the new spring options with it. When
        // its movement turns out to be impossible to calculate, this command is still to be carried out.
        _is_command_pending = !_auto_angle_sync_enabled && _angle_anim.end == target;

        if (!_is_motion_invalid) {
            Servo::update_angle_anim_target(angle);
        }
        if (_is_motion_invalid || !std::isfinite(_angle_anim.springOptions().velocity)) {
            restart_motion(target);
        }
        _snap_to_target_on_rest = true;
    }

    uint32_t get_millis() override
    {
        return _port.millis();
    }

private:
    enum class Mode { Position = 0, PWM = 1 };

    ServoConfig_t _config;
    ScsServoPort& _port;
    uitk::Vector2i _runtime_raw_pos_limit;
    int _zero_pos      = 0;
    Mode _current_mode = Mode::Position;
    std::optional<int> _last_written_raw_pos;
    bool _is_motion_invalid  = false;
    bool _is_command_pending = false;

    static constexpr uint32_t kStallFeedbackIntervalMs = 50;
    static constexpr int kStallMinTargetDeltaRaw       = 8;
    static constexpr int kStallMaxPositionDeltaRaw     = 1;
    static constexpr int kStallCurrentRiseThreshold    = 80;
    static constexpr int kStallLoadRiseThreshold       = 150;
    static constexpr int kStallCurrentAbsThreshold     = 350;
    static constexpr int kStallLoadAbsThreshold        = 650;
    static constexpr int kStallConfirmSamples          = 2;

    uint32_t _last_stall_check_tick = 0;
    int _last_stall_raw_pos         = 0;
    int _last_stall_current_abs     = 0;
    int _last_stall_load_abs        = 0;
    int _last_stall_direction       = 0;
    int _stall_confirm_count        = 0;
    bool _last_stall_feedback_valid = false;

    static int abs_int(int value)
    {
        return value < 0 ? -value : value;
    }

    bool is_raw_pos_valid(int raw_pos) const
    {
        return raw_pos >= _config.rawPosLimit.x && raw_pos <= _config.rawPosLimit.y;
    }

    int raw_pos_to_angle(int raw_pos) const
    {
        return (raw_pos - _zero_pos) * 5 * 10 / 16;
    }

    void reset_runtime_limits()
    {
        _runtime_raw_pos_limit = _config.rawPosLimit;
        set_angle_limit(_config.angleLimit);
        reset_stall_detection();
    }

    void reset_stall_detection()
    {
        _last_stall_feedback_valid = false;
        _last_stall_direction      = 0;
        _stall_confirm_count       = 0;
    }

    bool update_stall_protection(int target_raw_pos)
    {
        if (!_config.enableStallProtection) {
            return false;
        }

        const uint32_t now = _port.millis();
        if (now - _last_stall_check_tick < kStallFeedbackIntervalMs) {
            return false;
        }
        _last_stall_check_tick = now;

        ScsServoFeedback feedback;
        if (!_port.readFeedback(_config.id, feedback)) {
            reset_stall_detection();
            return false;
        }

        const int current_raw_pos = feedback.rawPos;
        const int current_abs     = abs_int(feedback.current);
        const int load_abs        = abs_int(feedback.load);

        if (!is_raw_pos_valid(current_raw_pos)) {
            reset_stall_detection();
            return false;
        }

        const int target_delta = target_raw_pos - current_raw_pos;
        if (abs_int(target_delta) < kStallMinTargetDeltaRaw) {
            reset_stall_detection();
            return false;
        }

        const int direction = target_delta > 0 ? 1 : -1;
        if (_last_stall_feedback_valid && direction == _last_stall_direction) {
            const int pos_delta = abs_int(current_raw_pos - _last_stall_raw_pos);
            const bool position_stuck = pos_delta <= kStallMaxPositionDeltaRaw;
            const bool current_spike  = current_abs >= kStallCurrentAbsThreshold ||
                                       current_abs - _last_stall_current_abs >= kStallCurrentRiseThreshold;
            const bool load_spike = load_abs >= kStallLoadAbsThreshold ||
                                    load_abs - _last_stall_load_abs >= kStallLoadRiseThreshold;

            if (position_stuck && (current_spike || load_spike)) {
                _stall_confirm_count++;
            } else if (pos_delta > kStallMaxPositionDeltaRaw) {
                _stall_confirm_count = 0;
            }
        } else {
            _stall_confirm_count = 0;
        }

        _last_stall_raw_pos         = current_raw_pos;
        _last_stall_current_abs     = current_abs;
        _last_stall_load_abs        = load_abs;
        _last_stall_direction       = direction;
        _last_stall_feedback_valid = true;

        if (_stall_confirm_count < kStallConfirmSamples) {
            return false;
        }

        handle_stall(current_raw_pos, direction, current_abs, load_abs);
        return true;
    }

    void handle_stall(int raw_pos, int direction, int current_abs, int load_abs)
    {
        int angle = raw_pos_to_angle(raw_pos);
        angle     = uitk::clamp(angle, _config.angleLimit.x, _config.angleLimit.y);

        auto angle_limit = getAngleLimit();
        if (direction > 0) {
            if (raw_pos < _runtime_raw_pos_limit.y) {
                _runtime_raw_pos_limit.y = raw_pos;
            }
            if (angle < angle_limit.y) {
                angle_limit.y = angle;
            }
        } else {
            if (raw_pos > _runtime_raw_pos_limit.x) {
                _runtime_raw_pos_limit.x = raw_pos;
            }
            if (angle > angle_limit.x) {
                angle_limit.x = angle;
            }
        }
        set_angle_limit(angle_limit);
        stop_motion_at_angle(angle);
        reset_stall_detection();

        check_mode(Mode::Position);
        write_raw_pos(raw_pos);

        mclog::tagWarn(_tag,
                       "id: {} stall detected, raw: {}, angle: {}, dir: {}, current: {}, load: {}, limit: [{}, {}]",
                       _config.id, raw_pos, angle, direction, current_abs, load_abs, angle_limit.x, angle_limit.y);
    }

    void write_raw_pos(int raw_pos)
    {
        _port.writePos(_config.id, raw_pos);
        _last_written_raw_pos = raw_pos;
    }

    /**
     * @brief Stay at the last written position without writing it again. The servo keeps pushing towards it, so
     *        the stall protection goes on.
     *
     */
    void hold_position()
    {
        if (_last_written_raw_pos) {
            update_stall_protection(*_last_written_raw_pos);
        }
    }

    /**
     * @brief Move to the target from a rest, with the current spring options and nothing else of the last movement
     *
     */
    void restart_motion(int target)
    {
        _is_motion_invalid  = false;
        _is_command_pending = false;

        auto spring_options     = _angle_anim.springOptions();
        spring_options.velocity = 0.0f;

        // One step at the start position gives the new spring its speed of zero
        uitk::AnimateValue angle_anim(_auto_angle_sync_enabled ? getCurrentAngle() : get_held_angle());
        angle_anim.updateWithDelta(0.0f);
        angle_anim.springOptions() = spring_options;
        angle_anim                 = target;
        _angle_anim                = std::move(angle_anim);
    }

    /**
     * @brief Angle of the last written position
     *
     */
    int get_held_angle() const
    {
        const int angle = _last_written_raw_pos ? raw_pos_to_angle(*_last_written_raw_pos) : getAngleLimit().x;
        return uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);
    }

    void check_mode(Mode targetMode)
    {
        if (targetMode == _current_mode) {
            return;
        }

        _port.switchMode(_config.id, static_cast<uint8_t>(targetMode));
        _current_mode = targetMode;
    }
};

}  // namespace stackchan::motion
