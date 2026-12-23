#pragma once

#include "timing_stats.hpp"

#include "fsim/autopilot.hpp"
#include "fsim/hil/frame.hpp"
#include "fsim/hil/messages.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace fsim::server
{

    inline constexpr double hil_command_timeout = 0.1;

    struct HilCounters
    {
        long sensors_sent{0};
        long commands_received{0};
        long gains_uploads{0};
        std::uint16_t board_receive_errors{0};
    };

    class HilSession
    {
    public:
        explicit HilSession(const AutopilotGains &gains) noexcept;

        hil::EncodedFrame sensor_frame(const hil::SensorMessage &message, double now) noexcept;
        hil::EncodedFrame gains_frame() noexcept;
        std::optional<hil::EncodedFrame> receive(std::byte value, double now);
        std::optional<SurfaceCommand> command(double now) const noexcept;

        const HilCounters &counters() const noexcept
        {
            return counters_;
        }

        std::uint32_t receive_errors() const noexcept
        {
            return decoder_.crc_errors() + decoder_.framing_errors();
        }

        const TimingStats &round_trip_micros() const noexcept
        {
            return round_trip_micros_;
        }

        const TimingStats &board_step_micros() const noexcept
        {
            return board_step_micros_;
        }

    private:
        struct Pending
        {
            std::uint16_t sequence{0};
            double sent_at{0.0};
            bool waiting{false};
        };

        void accept(const hil::CommandMessage &message, std::uint16_t sequence, double now);
        Pending &pending(std::uint16_t sequence) noexcept;

        AutopilotGains gains_;
        hil::FrameDecoder decoder_;
        std::uint16_t sequence_{0};
        std::array<Pending, 64> pending_{};
        std::optional<SurfaceCommand> command_;
        double command_time_{0.0};
        HilCounters counters_;
        TimingStats round_trip_micros_;
        TimingStats board_step_micros_;
    };

}
