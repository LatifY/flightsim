#include "flight_server.hpp"

#include "pilot_input.hpp"

#include "fsim/aero.hpp"
#include "fsim/atmosphere.hpp"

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
        using Clock = chrono::steady_clock;

        constexpr auto report_interval = chrono::seconds{5};

        double seconds_between(Clock::time_point from, Clock::time_point to)
        {
            return chrono::duration<double>(to - from).count();
        }

        double micros_between(Clock::time_point from, Clock::time_point to)
        {
            return chrono::duration<double, micro>(to - from).count();
        }

        Clock::duration tick_length()
        {
            return chrono::duration_cast<Clock::duration>(chrono::duration<double>(physics_step));
        }

        string percentiles(const TimingStats &stats)
        {
            return format("p50 {:.1f}  p99 {:.1f}  max {:.1f} us", stats.percentile(0.5), stats.percentile(0.99), stats.max());
        }
    }

    FlightServer::FlightServer(const Airplane &airplane, const TrimPoint &trim_point, UdpSocket socket, Endpoint client, double duration)
        : airplane_{airplane}, trim_point_{trim_point}, socket_{std::move(socket)}, client_{client}, duration_{duration}, state_{trim_point.state}
    {
    }

    void FlightServer::run(const volatile sig_atomic_t &stop_requested)
    {
        const Clock::duration tick = tick_length();
        const Clock::time_point start = Clock::now();
        Clock::time_point previous = start;
        Clock::time_point next_wake = start + tick;
        Clock::time_point next_report = start + report_interval;

        while (stop_requested == 0 && !finished())
        {
            this_thread::sleep_until(next_wake);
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
            const optional<net::InputPacket> packet = net::decode_input(span<const byte>(buffer).first(*size));
            if (packet)
            {
                pilot_input_ = packet->payload;
                last_input_time_ = sim_time();
                ++inputs_received_;
            }
            else
            {
                ++inputs_rejected_;
            }
        }
    }

    Controls FlightServer::current_controls() const noexcept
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
            net::make_state_payload(state_, air_data(state_.velocity_body, density), controls),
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
             << format("inputs    {} accepted, {} rejected, {} resets\n", inputs_received_, inputs_rejected_, resets_)
             << format("step      {}\n", percentiles(step_micros_))
             << format("wake late {}\n", percentiles(wake_lateness_micros_))
             << format("dropped   {:.3f} s of backlog\n", physics_clock_.dropped_time())
             << flush;
    }

}
