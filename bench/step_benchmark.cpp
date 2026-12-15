#include "fsim/rigid_body.hpp"

#include <chrono>
#include <format>
#include <iostream>

using namespace std;
using namespace fsim;

int main()
{
    constexpr long step_count = 10'000'000;
    constexpr double dt = 0.005;

    const RigidBody body{13.5, Mat3{{0.82, 0.0, -0.12, 0.0, 1.14, 0.0, -0.12, 0.0, 1.76}}};
    const auto gravity = [&](const State &s) { return Wrench{body.gravity_force_body(s.attitude), {}}; };
    State state{
        .velocity_body = {25.0, 0.0, 0.0},
        .angular_velocity_body = {0.1, 0.2, 0.05},
    };

    const auto start = chrono::steady_clock::now();
    for (long i = 0; i < step_count; ++i)
    {
        state = step(body, state, dt, gravity);
    }
    const chrono::duration<double> elapsed = chrono::steady_clock::now() - start;

    const double ns_per_step = elapsed.count() * 1e9 / static_cast<double>(step_count);
    const double simulated_seconds = static_cast<double>(step_count) * dt;
    cout << format("rk4 rigid-body step   {:.1f} ns/step\n", ns_per_step);
    cout << format("steps                 {} ({:.0f} s simulated in {:.3f} s)\n", step_count, simulated_seconds,
                   elapsed.count());
    cout << format("real-time factor      {:.0f}x\n", simulated_seconds / elapsed.count());
    cout << format("final state checksum  {:.6e}\n", norm(state.position_ned) + norm(state.angular_velocity_body));
}
