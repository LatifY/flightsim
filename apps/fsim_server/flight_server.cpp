#include "flight_server.hpp"

#include "pilot_input.hpp"

#include "fsim/aero.hpp"
#include "fsim/atmosphere.hpp"
#include "fsim/autopilot_design.hpp"
#include "fsim/autopilot_loop.hpp"
#include "fsim/sensors.hpp"

#include <array>
#include <chrono>
#include <format>
#include <iostream>
#include <thread>
#include <utility>

using namespace std;

namespace fsim::server
{
    namespace
    {
        constexpr auto report_interval = chrono::seconds{5};

        double seconds_between(chrono::steady_clock::time_point from, chrono::steady_clock::time_point to)
        {
            return chrono::duration<double>(to - from).count();
        }

        double micros_between(chrono::steady_clock::time_point from, chrono::steady_clock::time_point to)
        {
            return chrono::duration<double, micro>(to - from).count();
        }

        chrono::steady_clock::duration tick_length()
        {
            return chrono::duration_cast<chrono::steady_clock::duration>(chrono::duration<double>(physics_step));
        }

        constexpr auto autopilot_period = static_cast<float>(physics_step * steps_per_autopilot_update);

        optional<AutopilotMode> to_mode(uint8_t value)
        {
            if (value > static_cast<uint8_t>(AutopilotMode::hold))
            {
                return nullopt;
            }
            return static_cast<AutopilotMode>(value);
        }

        string percentiles(const TimingStats &stats)
        {
            return format("p50 {:.1f}  p99 {:.1f}  max {:.1f} us", stats.percentile(0.5), stats.percentile(0.99), stats.max());
        }
    }

    FlightServer::FlightServer(const Airplane &airplane, const TrimPoint &trim_point, UdpSocket socket, Endpoint client, double duration, optional<SerialPort> board)
        : airplane_{airplane}, trim_point_{trim_point}, socket_{std::move(socket)}, client_{client}, duration_{duration}, state_{trim_point.state},
          gains_{design_autopilot(linearize(airplane, trim_point), trim_point)}, autopilot_{gains_}, autopilot_controls_{trim_point.controls}
    {
        if (board)
        {
            board_.emplace(HilLink{std::move(*board), HilSession{gains_}});
        }
    }

    void FlightServer::run(const volatile sig_atomic_t &stop_requested)
    {
        const Clock::duration tick = tick_length();
        const Clock::time_point start = Clock::now();
        start_ = start;
        Clock::time_point previous = start;
        Clock::time_point next_wake = start + tick;
        Clock::time_point next_report = start + report_interval;

        while (stop_requested == 0 && !finished())
        {
            wait_until(next_wake);
            const Clock::time_point now = Clock::now();
            wake_lateness_micros_.add(micros_between(next_wake, now));
            next_wake = max(next_wake + tick, now);

            const int steps = physics_clock_.advance(seconds_between(previous, now));
            previous = now;
            drain_inputs();
            for (int i = 0; i < steps && !finished(); ++i)
            {
                advance_one_step();
            }
            if (now >= next_report)
            {
                report();
                next_report += report_interval;
            }
        }
        print_summary(seconds_between(start, Clock::now()));
    }

    void FlightServer::wait_until(Clock::time_point wake)
    {
        while (board_ && board_->port.connected() && Clock::now() < wake)
        {
            if (board_->port.wait_readable(wake - Clock::now()))
            {
                read_board();
            }
        }
        this_thread::sleep_until(wake);
    }

    void FlightServer::read_board()
    {
        array<byte, 256> buffer{};
        for (const byte value : board_->port.read(buffer))
        {
            if (const optional<hil::EncodedFrame> reply = board_->session.receive(value, wall_time()))
            {
                send_to_board(*reply);
            }
        }
    }

    void FlightServer::send_to_board(const hil::EncodedFrame &frame)
    {
        if (!board_->port.write(frame.data()))
        {
            ++board_write_failures_;
        }
    }

    double FlightServer::wall_time() const noexcept
    {
        return seconds_between(start_, Clock::now());
    }

    double FlightServer::sim_time() const noexcept
    {
        return static_cast<double>(steps_) * physics_step;
    }

    bool FlightServer::finished() const noexcept
    {
        return duration_ > 0.0 && sim_time() >= duration_;
    }

    void FlightServer::drain_inputs()
    {
        array<byte, 64> buffer{};
        while (const optional<size_t> size = socket_.receive(buffer))
        {
            accept(span<const byte>(buffer).first(*size));
        }
    }

    void FlightServer::accept(span<const byte> datagram)
    {
        if (const optional<net::InputPacket> input = net::decode_input(datagram))
        {
            pilot_input_ = input->payload;
            last_input_time_ = sim_time();
            ++inputs_received_;
            return;
        }
        const optional<net::AutopilotPacket> command = net::decode_autopilot(datagram);
        if (command && to_mode(command->payload.mode))
        {
            autopilot_command_ = command->payload;
            ++autopilot_commands_;
            return;
        }
        ++inputs_rejected_;
    }

    Controls FlightServer::current_controls()
    {
        const AutopilotMode mode = *to_mode(autopilot_command_.mode);
        const Controls automatic = autopilot_controls(mode);
        return mode == AutopilotMode::off ? pilot_or_trim_controls() : automatic;
    }

    Controls FlightServer::autopilot_controls(AutopilotMode mode)
    {
        const AutopilotTargets targets{autopilot_command_.target_altitude, autopilot_command_.target_course, autopilot_command_.target_airspeed};
        if (board_)
        {
            return board_controls(mode, targets);
        }
        if (steps_ % steps_per_autopilot_update == 0)
        {
            autopilot_controls_ = to_controls(autopilot_.step(mode, sense(state_), targets, autopilot_period));
        }
        return autopilot_controls_;
    }

    Controls FlightServer::board_controls(AutopilotMode mode, const AutopilotTargets &targets)
    {
        if (steps_ % steps_per_autopilot_update == 0 && board_->port.connected())
        {
            send_to_board(board_->session.sensor_frame({sense(state_), mode, targets}, wall_time()));
        }
        const optional<SurfaceCommand> command = board_->session.command(wall_time());
        if (!command)
        {
            ++board_fallback_steps_;
        }
        return command ? to_controls(*command) : trim_point_.controls;
    }

    Controls FlightServer::pilot_or_trim_controls() const noexcept
    {
        return active_controls(trim_point_.controls, pilot_input_, sim_time() - last_input_time_);
    }

    void FlightServer::advance_one_step()
    {
        const Controls controls = current_controls();
        const Clock::time_point before = Clock::now();
        state_ = step(airplane_, state_, controls, physics_step);
        step_micros_.add(micros_between(before, Clock::now()));
        ++steps_;
        if (needs_reset(state_))
        {
            state_ = trim_point_.state;
            autopilot_.reset();
            if (board_)
            {
                send_to_board(board_->session.gains_frame());
            }
            ++resets_;
        }
        if (broadcast_ticker_.due(sim_time()))
        {
            broadcast(controls);
        }
    }

    void FlightServer::broadcast(const Controls &controls)
    {
        const double density = isa(altitude(state_)).density;
        const net::StatePacket packet{
            {net::PacketType::state, sequence_++, sim_time()},
            net::make_state_payload(state_, air_data(state_.velocity_body, density), controls, autopilot_command_),
        };
        if (!socket_.send_to(client_, net::encode(packet)))
        {
            ++send_failures_;
        }
    }

    void FlightServer::report() const
    {
        cout << format("sim {:7.1f} s | altitude {:7.1f} m | sent {:6} | inputs {:5} | step p99 {:5.1f} us | wake late p99 {:6.1f} us\n",
                       sim_time(), altitude(state_), sequence_, inputs_received_,
                       step_micros_.percentile(0.99), wake_lateness_micros_.percentile(0.99))
             << flush;
    }

    void FlightServer::print_summary(double wall_seconds) const
    {
        const double simulated = sim_time();
        cout << format("summary   sim {:.2f} s in wall {:.2f} s, {} steps, {} state packets, {} send failures\n",
                       simulated, wall_seconds, steps_, sequence_, send_failures_)
             << format("inputs    {} accepted, {} autopilot commands, {} rejected, {} resets\n", inputs_received_, autopilot_commands_, inputs_rejected_, resets_)
             << format("step      {}\n", percentiles(step_micros_))
             << format("wake late {}\n", percentiles(wake_lateness_micros_))
             << format("dropped   {:.3f} s of backlog\n", physics_clock_.dropped_time());
        if (board_)
        {
            const HilSession &session = board_->session;
            const HilCounters &counters = session.counters();
            cout << format("board     {} sensor frames, {} commands, {} gains uploads, {} write failures\n",
                           counters.sensors_sent, counters.commands_received, counters.gains_uploads, board_write_failures_)
                 << format("board err {} on the server, {} on the board, {} steps flown on trim\n",
                           session.receive_errors(), counters.board_receive_errors, board_fallback_steps_)
                 << format("round trip {}\n", percentiles(session.round_trip_micros()))
                 << format("board step {}\n", percentiles(session.board_step_micros()));
        }
        cout << flush;
    }

}
