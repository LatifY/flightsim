#pragma once

#include "fsim/autopilot.hpp"
#include "fsim/hil/frame.hpp"

#include <cstdint>
#include <optional>

namespace fsim::hil
{

    struct SensorMessage
    {
        AutopilotSensors sensors;
        AutopilotMode mode{AutopilotMode::off};
        AutopilotTargets targets;
    };

    struct CommandMessage
    {
        SurfaceCommand command;
        std::uint32_t step_micros{0};
        std::uint16_t receive_errors{0};
    };

    Frame to_frame(std::uint16_t sequence, const SensorMessage &message) noexcept;
    Frame to_frame(std::uint16_t sequence, const CommandMessage &message) noexcept;
    Frame to_frame(std::uint16_t sequence, const AutopilotGains &gains) noexcept;
    Frame gains_request(std::uint16_t sequence) noexcept;

    std::optional<SensorMessage> to_sensors(const Frame &frame) noexcept;
    std::optional<CommandMessage> to_command(const Frame &frame) noexcept;
    std::optional<AutopilotGains> to_gains(const Frame &frame) noexcept;

}
