#include "csv_writer.hpp"
#include "options.hpp"
#include "scenario.hpp"

#include "fsim/airplane.hpp"
#include "fsim/autopilot_design.hpp"
#include "fsim/autopilot_loop.hpp"
#include "fsim/trim.hpp"

#include <chrono>
#include <cmath>
#include <format>
#include <fstream>
#include <iostream>
#include <numbers>

using namespace std;
using namespace fsim;
using namespace fsim::cli;

namespace
{
    struct RunSummary
    {
        State final_state;
        long steps;
        double wall_seconds;
    };

    Doublet doublet_from(const Options &options)
    {
        return {options.doublet_start, options.doublet_width, options.doublet_amplitude_deg * numbers::pi / 180.0};
    }

    RunSummary run(const Airplane &airplane, const TrimPoint &trim_point, const Options &options, ostream &csv)
    {
        const Doublet doublet = doublet_from(options);
        const auto steps = static_cast<long>(lround(options.duration / options.time_step));
        const auto record_every = static_cast<long>(lround(options.record_interval / options.time_step));

        State state = trim_point.state;
        const auto start = chrono::steady_clock::now();
        for (long i = 0; i <= steps; ++i)
        {
            const double time = static_cast<double>(i) * options.time_step;
            const Controls controls = doublet_controls(trim_point.controls, doublet, time);
            if (i % record_every == 0)
            {
                write_csv_row(csv, time, state, controls);
            }
            if (i < steps)
            {
                state = step(airplane, state, controls, options.time_step);
            }
        }
        const chrono::duration<double> wall = chrono::steady_clock::now() - start;
        return {state, steps, wall.count()};
    }

    RunSummary run_autopilot(const Airplane &airplane, const TrimPoint &trim_point, const Options &options, ostream &csv)
    {
        const AutopilotGains gains = design_autopilot(linearize(airplane, trim_point), trim_point);
        AutopilotLoop loop{airplane, trim_point, gains};
        const auto steps = static_cast<long>(lround(options.duration / autopilot_physics_step));
        const auto record_every = static_cast<long>(lround(options.record_interval / autopilot_physics_step));

        const auto start = chrono::steady_clock::now();
        for (long i = 0; i <= steps; ++i)
        {
            const AutopilotTargets targets = autopilot_step_targets(options.airspeed, options.altitude, loop.time());
            if (i % record_every == 0)
            {
                write_autopilot_csv_row(csv, loop.time(), loop.state(), loop.controls(), targets);
            }
            if (i < steps)
            {
                loop.advance(AutopilotMode::hold, targets);
            }
        }
        const chrono::duration<double> wall = chrono::steady_clock::now() - start;
        return {loop.state(), steps, wall.count()};
    }

    void print_trim(const TrimPoint &point)
    {
        const double to_deg = 180.0 / numbers::pi;
        cout << format("trim      alpha {:.2f} deg, elevator {:.2f} deg, throttle {:.3f}, {} iterations, residual {:.1e}\n",
                       point.alpha * to_deg, point.controls.elevator * to_deg, point.controls.throttle, point.iterations, point.residual);
    }

    void print_summary(const RunSummary &summary, const Options &options)
    {
        const double simulated = options.duration;
        cout << format("simulated {:.1f} s in {} steps, wall {:.1f} ms, {:.0f}x real time\n",
                       simulated, summary.steps, summary.wall_seconds * 1e3, simulated / summary.wall_seconds);
        cout << format("final     altitude {:.2f} m, airspeed {:.2f} m/s\n",
                       altitude(summary.final_state), norm(summary.final_state.velocity_body));
        cout << format("wrote     {}\n", options.output);
    }
}

int main(int argc, char **argv)
{
    const optional<Options> options = parse_options(argc, argv);
    if (!options)
    {
        return 1;
    }
    if (options->show_help)
    {
        print_usage(cout);
        return 0;
    }

    const Airplane airplane{aerosonde()};
    const optional<TrimPoint> trim_point = trim(airplane, {options->airspeed, options->altitude});
    if (!trim_point)
    {
        cerr << "fsim_cli: trim did not converge\n";
        return 1;
    }
    print_trim(*trim_point);

    ofstream csv{options->output};
    if (!csv)
    {
        cerr << "fsim_cli: cannot open " << options->output << '\n';
        return 1;
    }
    const bool autopilot = options->scenario == "autopilot";
    if (autopilot)
    {
        write_autopilot_csv_header(csv);
    }
    else
    {
        write_csv_header(csv);
    }
    const RunSummary summary = autopilot ? run_autopilot(airplane, *trim_point, *options, csv) : run(airplane, *trim_point, *options, csv);
    print_summary(summary, *options);
    return 0;
}
