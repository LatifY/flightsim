#pragma once

#include "fsim/pid.hpp"

#include <cstdint>

namespace fsim
{

    enum class AutopilotMode : std::uint8_t
    {
        off = 0,
        wings_level = 1,
        hold = 2,
    };

    struct AutopilotSensors
    {
        float roll{0.0f};
        float pitch{0.0f};
        float roll_rate{0.0f};
        float pitch_rate{0.0f};
        float yaw_rate{0.0f};
        float airspeed{0.0f};
        float altitude{0.0f};
        float course{0.0f};
    };

    struct AutopilotTargets
    {
        float altitude{0.0f};
        float course{0.0f};
        float airspeed{0.0f};
    };

    struct SurfaceCommand
    {
        float elevator{0.0f};
        float aileron{0.0f};
        float rudder{0.0f};
        float throttle{0.0f};
    };

    struct AutopilotGains
    {
        PidGains roll;
        PidGains course;
        PidGains pitch;
        PidGains altitude;
        PidGains airspeed;
        SurfaceCommand trim;
        float trim_pitch{0.0f};
    };

    float wrap_angle(float angle) noexcept;

    class Autopilot
    {
    public:
        explicit Autopilot(const AutopilotGains &gains) noexcept;

        SurfaceCommand step(AutopilotMode mode, const AutopilotSensors &sensors, const AutopilotTargets &targets, float dt) noexcept;
        void reset() noexcept;

    private:
        float hold_roll(const AutopilotSensors &sensors, float roll_command, float dt) noexcept;
        float hold_pitch(const AutopilotSensors &sensors, float pitch_command, float dt) noexcept;

        AutopilotGains gains_;
        Pid roll_;
        Pid course_;
        Pid pitch_;
        Pid altitude_;
        Pid airspeed_;
        AutopilotMode last_mode_{AutopilotMode::off};
    };

}
