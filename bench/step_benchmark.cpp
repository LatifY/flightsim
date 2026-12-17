#include "fsim/airplane.hpp"
#include "fsim/rigid_body.hpp"
#include "fsim/trim.hpp"

#include <chrono>
#include <format>
#include <iostream>
#include <string_view>

using namespace std;
using namespace fsim;

namespace
{
    constexpr double dt = 0.005;

    template <typename StepFn>
    double measure(string_view name, long step_count, StepFn &&step_once)
    {
        const auto start = chrono::steady_clock::now();
        for (long i = 0; i < step_count; ++i)
        {
            step_once(i);
        }
        const chrono::duration<double> elapsed = chrono::steady_clock::now() - start;

        const double ns_per_step = elapsed.count() * 1e9 / static_cast<double>(step_count);
        const double simulated_seconds = static_cast<double>(step_count) * dt;
        cout << format("{:<22}{:>8.1f} ns/step  {:>8.0f}x real time  ({} steps)\n", name, ns_per_step,
                       simulated_seconds / elapsed.count(), step_count);
        return ns_per_step;
    }

    void rigid_body_case()
    {
        const Airplane airplane{aerosonde()};
        const RigidBody &body = airplane.body();
        const auto gravity = [&](const State &s) { return Wrench{body.gravity_force_body(s.attitude), {}}; };
        State state{
            .velocity_body = {25.0, 0.0, 0.0},
            .angular_velocity_body = {0.1, 0.2, 0.05},
        };
        measure("rigid body + gravity", 10'000'000, [&](long) { state = step(body, state, dt, gravity); });
        cout << format("  checksum {:.6e}\n", norm(state.position_ned) + norm(state.angular_velocity_body));
    }

    void airplane_case()
    {
        const Airplane airplane{aerosonde()};
        const TrimPoint trimmed = *trim(airplane, {25.0, 100.0});
        constexpr long steps_per_flight = 12'000;
        State state = trimmed.state;
        measure("full airplane", 2'000'000, [&](long i) {
            if (i % steps_per_flight == 0)
            {
                state = trimmed.state;
            }
            state = step(airplane, state, trimmed.controls, dt);
        });
        cout << format("  checksum {:.6e}\n", norm(state.position_ned) + norm(state.velocity_body));
    }
}

int main()
{
    rigid_body_case();
    airplane_case();
}
