#pragma once

#include <cmath>
#include "stdint.h"

namespace motor
{

struct stall_config_t
{
    bool enabled = false;
    float current_threshold = 0.0f; // model-specific: Nm for DM/LK, raw feedback units for DJI
    float motion_threshold = 0.01f; // rad, position change below this counts as no motion
    float trigger_time = 0.25f;     // seconds
};

class stall_detector
{
public:
    void configure(const stall_config_t& config) noexcept
    {
        config_ = config;
        reset();
    }

    void reset() noexcept
    {
        anchor_ = 0.0f;
        still_time_ = 0.0f;
        blocked_ = false;
    }

    bool blocked() const noexcept
    {
        return blocked_;
    }

    // Call once per control cycle. A stall needs a pushing current, and the motor must not have
    // moved by motion_threshold during trigger_time.
    bool update(float position, float current, float dt) noexcept
    {
        if (!config_.enabled || !(dt > 0.0f) || !std::isfinite(dt) ||
            !std::isfinite(position) || !std::isfinite(current) ||
            config_.current_threshold <= 0.0f || config_.motion_threshold <= 0.0f ||
            config_.trigger_time <= 0.0f)
        {
            reset();
            return false;
        }
        // Below the current threshold the motor is not pushing, so restart the motion window.
        if (std::fabs(current) < config_.current_threshold)
        {
            anchor_ = position;
            still_time_ = 0.0f;
            blocked_ = false;
            return false;
        }
        if (std::fabs(position - anchor_) >= config_.motion_threshold)
        {
            anchor_ = position;
            still_time_ = 0.0f;
        }
        else
        {
            still_time_ += dt;
        }
        blocked_ = still_time_ >= config_.trigger_time;
        return blocked_;
    }

private:
    stall_config_t config_{};
    float anchor_ = 0.0f;
    float still_time_ = 0.0f;
    bool blocked_ = false;
};

class tx_schedule
{
public:
    bool set_period(uint32_t us) noexcept
    {
        if (!us)
        {
            return false;
        }
        period_ = us;
        return true;
    }

    bool due(uint32_t now) const noexcept
    {
        return !sent_ || uint32_t(now - last_) >= period_;
    }

    void mark_sent(uint32_t now) noexcept
    {
        last_ = now;
        sent_ = true;
    }

private:
    uint32_t period_ = 1000, last_ = 0;
    bool sent_ = false;
};

} // namespace motor
