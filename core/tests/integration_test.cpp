#include "fsim/rigid_body.hpp"

#include "fsim/constants.hpp"
#include "math_test_support.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using namespace std;

namespace fsim
{
    namespace
    {

        using test::vec_near;

        State run(const RigidBody &body, State state, double dt, double duration, auto wrench_at)
        {
            const auto steps = static_cast<long>(lround(duration / dt));
            for (long i = 0; i < steps; ++i)
            {
                state = step(body, state, dt, wrench_at);
            }
            return state;
        }

        Vec3 angular_momentum_ned(const RigidBody &body, const State &s)
        {
            return rotate(s.attitude, body.inertia() * s.angular_velocity_body);
        }

        double rotational_energy(const RigidBody &body, const State &s)
        {
            return 0.5 * dot(s.angular_velocity_body, body.inertia() * s.angular_velocity_body);
        }

        TEST(Rk4, IntegratesExponentialGrowthToFourthOrder)
        {
            double x = 1.0;
            for (int i = 0; i < 10; ++i)
            {
                x = rk4_step(x, 0.1, [](double value) { return value; });
            }

            EXPECT_NEAR(x, exp(1.0), 3e-6);
        }

        TEST(Rk4, FreeFallMatchesAnalyticSolution)
        {
            const RigidBody body{2.0, Mat3::identity()};
            const State start{
                .position_ned = {10.0, -5.0, -1000.0},
                .velocity_body = {25.0, 1.0, -2.0},
                .attitude = Quat::from_axis_angle({0.3, 1.0, 0.2}, 0.6),
            };
            const double duration = 3.0;
            const auto gravity = [&](const State &s) { return Wrench{body.gravity_force_body(s.attitude), {}}; };

            const State end = run(body, start, 0.005, duration, gravity);

            const Vec3 initial_velocity_ned = rotate(start.attitude, start.velocity_body);
            const Vec3 expected = start.position_ned + initial_velocity_ned * duration + Vec3{0.0, 0.0, 0.5 * standard_gravity * duration * duration};
            EXPECT_TRUE(vec_near(end.position_ned, expected, 1e-9));
        }

        TEST(Rk4, TorqueFreeTumbleConservesEnergyAndAngularMomentum)
        {
            const RigidBody body{1.0, Mat3{{1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0}}};
            const State start{.angular_velocity_body = {0.05, 2.0, 0.05}};
            const auto no_wrench = [](const State &) { return Wrench{}; };

            const State end = run(body, start, 0.005, 30.0, no_wrench);

            const double energy_before = rotational_energy(body, start);
            const Vec3 momentum_before = angular_momentum_ned(body, start);
            EXPECT_NEAR(rotational_energy(body, end) / energy_before, 1.0, 1e-9);
            EXPECT_TRUE(vec_near(angular_momentum_ned(body, end), momentum_before, 1e-9 * norm(momentum_before)));
        }

        double attitude_error_after_spin(double dt)
        {
            const RigidBody body{1.0, Mat3::identity()};
            const Vec3 omega{0.4, -0.7, 1.1};
            const State start{.angular_velocity_body = omega};
            const double duration = 4.0;

            const State end = run(body, start, dt, duration, [](const State &) { return Wrench{}; });

            const Quat exact = Quat::from_axis_angle(omega, norm(omega) * duration);
            const Vec3 probe{1.0, 2.0, 3.0};
            return norm(rotate(end.attitude, probe) - rotate(exact, probe));
        }

        TEST(Rk4, ErrorShrinksSixteenfoldWhenStepIsHalved)
        {
            const vector<double> steps{0.08, 0.04, 0.02};
            vector<double> errors;
            for (const double dt : steps)
            {
                errors.push_back(attitude_error_after_spin(dt));
            }

            for (size_t i = 1; i < errors.size(); ++i)
            {
                const double order = log2(errors[i - 1] / errors[i]);
                EXPECT_GT(order, 3.8) << "dt " << steps[i];
                EXPECT_LT(order, 4.2) << "dt " << steps[i];
            }
        }

    }
}
