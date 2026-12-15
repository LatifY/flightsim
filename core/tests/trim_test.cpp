#include "fsim/trim.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {

        constexpr double dt = 0.005;
        constexpr TrimTarget cruise{.airspeed = 25.0, .altitude = 100.0};

        const Airplane &aerosonde_airplane()
        {
            static const Airplane airplane{aerosonde()};
            return airplane;
        }

        TrimPoint trimmed(const TrimTarget &target)
        {
            const optional<TrimPoint> point = trim(aerosonde_airplane(), target);
            if (!point)
            {
                ADD_FAILURE() << "trim did not converge at " << target.airspeed << " m/s";
                return {};
            }
            return *point;
        }

        State fly(State state, const Controls &controls, double duration)
        {
            const auto steps = static_cast<long>(lround(duration / dt));
            for (long i = 0; i < steps; ++i)
            {
                state = step(aerosonde_airplane(), state, controls, dt);
            }
            return state;
        }

        double roll_angle(const State &state)
        {
            return asin(rotate(state.attitude, Vec3{0.0, 1.0, 0.0}).z);
        }

        TEST(Trim, ConvergesAtCruise)
        {
            const TrimPoint point = trimmed(cruise);
            EXPECT_LT(point.residual, 1e-6);
            EXPECT_LT(point.iterations, 10);
            EXPECT_GT(point.controls.throttle, 0.0);
            EXPECT_LT(point.controls.throttle, 1.0);
            EXPECT_LT(abs(point.controls.elevator), 25.0 * numbers::pi / 180.0);
            EXPECT_GT(point.alpha, 0.0);
        }

        TEST(Trim, StateIsAnEquilibrium)
        {
            const TrimPoint point = trimmed(cruise);
            const State rate = aerosonde_airplane().derivative(point.state, point.controls);
            EXPECT_NEAR(norm(rate.velocity_body), 0.0, 1e-9);
            EXPECT_NEAR(norm(rate.angular_velocity_body), 0.0, 1e-9);
            EXPECT_NEAR(rate.position_ned.z, 0.0, 1e-9);
            EXPECT_NEAR(norm(rate.position_ned), cruise.airspeed, 1e-9);
        }

        TEST(Trim, AlphaFallsAsAirspeedRises)
        {
            double previous_alpha = trimmed({20.0, 100.0}).alpha;
            for (const double airspeed : {25.0, 30.0})
            {
                const double alpha = trimmed({airspeed, 100.0}).alpha;
                EXPECT_LT(alpha, previous_alpha) << "at " << airspeed << " m/s";
                previous_alpha = alpha;
            }
        }

        TEST(TrimmedFlight, HoldsAltitudeAndAirspeedForSixtySeconds)
        {
            const TrimPoint point = trimmed(cruise);
            const State end = fly(point.state, point.controls, 60.0);
            EXPECT_NEAR(altitude(end), cruise.altitude, 1e-3);
            EXPECT_NEAR(norm(end.velocity_body), cruise.airspeed, 1e-3);
            EXPECT_NEAR(roll_angle(end), 0.0, 1e-3);
        }

        TEST(TrimmedFlight, PitchDisturbanceDampsOut)
        {
            const TrimPoint point = trimmed(cruise);
            State disturbed = point.state;
            disturbed.angular_velocity_body = {0.0, 0.1, 0.0};
            const State end = fly(disturbed, point.controls, 20.0);
            EXPECT_LT(abs(end.angular_velocity_body.y), 0.01);
            EXPECT_NEAR(altitude(end), cruise.altitude, 0.5);
            EXPECT_NEAR(norm(end.velocity_body), cruise.airspeed, 0.1);
        }

        TEST(TrimmedFlight, SpiralModeDivergesAsCoefficientsPredict)
        {
            const LateralCoefficients &c = aerosonde().lateral;
            ASSERT_LT(c.roll_beta * c.yaw_r, c.yaw_beta * c.roll_r);

            const TrimPoint point = trimmed(cruise);
            State disturbed = point.state;
            disturbed.angular_velocity_body = {0.0, 0.0, 0.1};
            const double roll_after_10s = roll_angle(fly(disturbed, point.controls, 10.0));
            const double roll_after_30s = roll_angle(fly(disturbed, point.controls, 30.0));
            EXPECT_GT(abs(roll_after_30s), 5.0 * abs(roll_after_10s));
        }

    }
}
