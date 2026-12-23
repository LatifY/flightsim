#pragma once

#include "fsim/autopilot.hpp"
#include "fsim/hil/frame.hpp"
#include "fsim/hil/messages.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace fsim::hil
{

    inline constexpr float sensor_period = 0.01f;
    inline constexpr std::uint16_t max_bridged_periods = 10;

    class FlightController
    {
    public:
        std::optional<EncodedFrame> receive(std::byte value) noexcept;

        void report_step_time(std::uint32_t micros) noexcept
        {
            step_micros_ = micros;
        }

        bool configured() const noexcept
        {
            return autopilot_.has_value();
        }

        std::uint32_t receive_errors() const noexcept
        {
            return decoder_.crc_errors() + decoder_.framing_errors();
        }

    private:
        EncodedFrame answer(std::uint16_t sequence, const SensorMessage &message) noexcept;
        float elapsed_since_last(std::uint16_t sequence) noexcept;

        FrameDecoder decoder_;
        std::optional<Autopilot> autopilot_;
        std::optional<std::uint16_t> last_sequence_;
        std::uint32_t step_micros_{0};
    };

}
