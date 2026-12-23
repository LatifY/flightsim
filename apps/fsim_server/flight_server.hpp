#pragma once

#include "fixed_step_clock.hpp"
#include "hil_session.hpp"
#include "serial_port.hpp"
#include "timing_stats.hpp"
#include "udp_socket.hpp"

#include "fsim/airplane.hpp"
#include "fsim/autopilot.hpp"
#include "fsim/net/protocol.hpp"
#include "fsim/trim.hpp"

#include <chrono>
#include <csignal>
#include <cstdint>
#include <optional>

namespace fsim::server
{

    inline constexpr double physics_step = 0.005;
    inline constexpr double broadcast_period = 1.0 / 60.0;
    inline constexpr int max_catch_up_steps = 20;
    inline constexpr int steps_per_autopilot_update = 2;

    struct HilLink
    {
        SerialPort port;
        HilSession session;
    };

    class FlightServer
    {
    public:
        FlightServer(const Airplane &airplane, const TrimPoint &trim_point, UdpSocket socket, Endpoint client, double duration, std::optional<SerialPort> board = std::nullopt);

        void run(const volatile std::sig_atomic_t &stop_requested);

    private:
        using Clock = std::chrono::steady_clock;

        double sim_time() const noexcept;
        bool finished() const noexcept;
        void wait_until(Clock::time_point wake);
        void read_board();
        void send_to_board(const hil::EncodedFrame &frame);
        double wall_time() const noexcept;
        void drain_inputs();
        void accept(std::span<const std::byte> datagram);
        void advance_one_step();
        void broadcast(const Controls &controls);
        Controls current_controls();
        Controls autopilot_controls(AutopilotMode mode);
        Controls board_controls(AutopilotMode mode, const AutopilotTargets &targets);
        Controls pilot_or_trim_controls() const noexcept;
        void report() const;
        void print_summary(double wall_seconds) const;

        Airplane airplane_;
        TrimPoint trim_point_;
        UdpSocket socket_;
        Endpoint client_;
        double duration_;

        State state_;
        long steps_{0};
        std::optional<net::InputPayload> pilot_input_;
        double last_input_time_{0.0};
        AutopilotGains gains_;
        Autopilot autopilot_;
        std::optional<HilLink> board_;
        long board_write_failures_{0};
        long board_fallback_steps_{0};
        Clock::time_point start_{Clock::now()};
        net::AutopilotStatus autopilot_command_{};
        Controls autopilot_controls_{};
        FixedStepClock physics_clock_{physics_step, max_catch_up_steps};
        Ticker broadcast_ticker_{broadcast_period};
        std::uint32_t sequence_{0};

        long inputs_received_{0};
        long inputs_rejected_{0};
        long autopilot_commands_{0};
        long send_failures_{0};
        long resets_{0};
        TimingStats step_micros_;
        TimingStats wake_lateness_micros_;
    };

}
