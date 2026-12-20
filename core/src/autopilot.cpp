#include "fsim/autopilot.hpp"

#include <cmath>
#include <numbers>

using namespace std;

namespace fsim
{

    float wrap_angle(float angle) noexcept
    {
        constexpr float pi = numbers::pi_v<float>;
        return angle - 2.0f * pi * floor((angle + pi) / (2.0f * pi));
    }

    Autopilot::Autopilot(const AutopilotGains &gains) noexcept
        : gains_{gains}, roll_{gains.roll}, course_{gains.course}, pitch_{gains.pitch}, altitude_{gains.altitude}, airspeed_{gains.airspeed}
    {
    }

    SurfaceCommand Autopilot::step(AutopilotMode mode, const AutopilotSensors &sensors, const AutopilotTargets &targets, float dt) noexcept
    {
        if (mode != last_mode_)
        {
            reset();
            last_mode_ = mode;
        }

        SurfaceCommand command = gains_.trim;
        if (mode == AutopilotMode::off)
        {
            return command;
        }

        float roll_command = 0.0f;
        float pitch_command = gains_.trim_pitch;
        if (mode == AutopilotMode::hold)
        {
            roll_command = course_.update(wrap_angle(targets.course - sensors.course), 0.0f, dt);
            pitch_command += altitude_.update(targets.altitude - sensors.altitude, 0.0f, dt);
            command.throttle += airspeed_.update(targets.airspeed - sensors.airspeed, 0.0f, dt);
        }
        command.aileron += hold_roll(sensors, roll_command, dt);
        command.elevator += hold_pitch(sensors, pitch_command, dt);
        return command;
    }

    void Autopilot::reset() noexcept
    {
        roll_.reset();
        course_.reset();
        pitch_.reset();
        altitude_.reset();
        airspeed_.reset();
    }

    float Autopilot::hold_roll(const AutopilotSensors &sensors, float roll_command, float dt) noexcept
    {
        return roll_.update(roll_command - sensors.roll, sensors.roll_rate, dt);
    }

    float Autopilot::hold_pitch(const AutopilotSensors &sensors, float pitch_command, float dt) noexcept
    {
        return pitch_.update(pitch_command - sensors.pitch, sensors.pitch_rate, dt);
    }

}
