#include "fsim/aero.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace std;

namespace fsim
{
    namespace
    {

        const Aircraft plane = aerosonde();
        constexpr double sea_level_density = 1.225;

        Wrench wrench_at(double alpha, double beta, const Vec3 &omega = {}, const Controls &controls = {})
        {
            const double va = 25.0;
            const Vec3 velocity{va * cos(alpha) * cos(beta), va * sin(beta), va * sin(alpha) * cos(beta)};
            return aerodynamic_wrench(plane, air_data(velocity, sea_level_density), omega, controls);
        }

        TEST(AirData, LevelFlightHasNoAngles)
        {
            const AirData air = air_data({25.0, 0.0, 0.0}, sea_level_density);
            EXPECT_DOUBLE_EQ(air.airspeed, 25.0);
            EXPECT_DOUBLE_EQ(air.alpha, 0.0);
            EXPECT_DOUBLE_EQ(air.beta, 0.0);
            EXPECT_DOUBLE_EQ(air.dynamic_pressure, 0.5 * sea_level_density * 625.0);
        }

        TEST(AirData, AnglesFollowVelocityComponents)
        {
            const Vec3 velocity{20.0, 5.0, 3.0};
            const AirData air = air_data(velocity, sea_level_density);
            EXPECT_DOUBLE_EQ(air.alpha, atan2(3.0, 20.0));
            EXPECT_DOUBLE_EQ(air.beta, asin(5.0 / norm(velocity)));
        }

        TEST(AirData, ZeroVelocityIsFinite)
        {
            const AirData air = air_data({}, sea_level_density);
            EXPECT_EQ(air.airspeed, 0.0);
            EXPECT_EQ(air.beta, 0.0);
            EXPECT_EQ(air.dynamic_pressure, 0.0);
        }

        TEST(Aero, LiftIsLinearBelowStall)
        {
            const LongitudinalCoefficients &c = plane.longitudinal;
            EXPECT_NEAR(lift_coefficient(plane, 0.1), c.lift_0 + c.lift_alpha * 0.1, 1e-6);
        }

        TEST(Aero, LiftCollapsesPastStall)
        {
            EXPECT_LT(lift_coefficient(plane, 0.6), 0.5 * lift_coefficient(plane, 0.3));
        }

        TEST(Aero, DragIsParasiticWhereLinearLiftVanishes)
        {
            const LongitudinalCoefficients &c = plane.longitudinal;
            const double zero_lift_alpha = -c.lift_0 / c.lift_alpha;
            EXPECT_NEAR(drag_coefficient(plane, zero_lift_alpha), c.drag_parasitic, 1e-15);
            EXPECT_GT(drag_coefficient(plane, 0.2), c.drag_parasitic);
        }

        TEST(Aero, ZeroAlphaSplitsIntoDragAndLift)
        {
            const double qbar_s = 0.5 * sea_level_density * 625.0 * plane.geometry.wing_area;
            const Wrench w = wrench_at(0.0, 0.0);
            EXPECT_NEAR(w.force_body.x, -qbar_s * drag_coefficient(plane, 0.0), 1e-12);
            EXPECT_NEAR(w.force_body.z, -qbar_s * lift_coefficient(plane, 0.0), 1e-12);
        }

        TEST(Aero, SymmetricFlightHasNoLateralLoads)
        {
            const Wrench w = wrench_at(0.05, 0.0);
            EXPECT_EQ(w.force_body.y, 0.0);
            EXPECT_EQ(w.moment_body.x, 0.0);
            EXPECT_EQ(w.moment_body.z, 0.0);
        }

        TEST(Aero, PitchMomentRestoresAlpha)
        {
            EXPECT_LT(wrench_at(0.1, 0.0).moment_body.y, wrench_at(0.0, 0.0).moment_body.y);
        }

        TEST(Aero, TrailingEdgeDownElevatorPitchesNoseDown)
        {
            const Wrench neutral = wrench_at(0.0, 0.0);
            const Wrench deflected = wrench_at(0.0, 0.0, {}, {.elevator = 0.1});
            EXPECT_LT(deflected.moment_body.y, neutral.moment_body.y);
        }

        TEST(Aero, SideslipYawsIntoWindAndRollsAway)
        {
            const Wrench w = wrench_at(0.0, 0.05);
            EXPECT_LT(w.force_body.y, 0.0);
            EXPECT_GT(w.moment_body.z, 0.0);
            EXPECT_LT(w.moment_body.x, 0.0);
        }

        TEST(Aero, RatesAreDamped)
        {
            EXPECT_LT(wrench_at(0.0, 0.0, {0.5, 0.0, 0.0}).moment_body.x, 0.0);
            EXPECT_LT(wrench_at(0.0, 0.0, {0.0, 0.5, 0.0}).moment_body.y, wrench_at(0.0, 0.0).moment_body.y);
            EXPECT_LT(wrench_at(0.0, 0.0, {0.0, 0.0, 0.5}).moment_body.z, 0.0);
        }

        TEST(Propeller, ThrustGrowsWithThrottleInFittedRange)
        {
            double previous = propeller_output(plane.propeller, 25.0, sea_level_density, 0.5).thrust;
            for (const double throttle : {0.6, 0.7, 0.8, 0.9, 1.0})
            {
                const double thrust = propeller_output(plane.propeller, 25.0, sea_level_density, throttle).thrust;
                EXPECT_GT(thrust, previous) << "at throttle " << throttle;
                previous = thrust;
            }
            EXPECT_GT(previous, 0.0);
        }

        TEST(Propeller, ReactionTorqueOpposesPropeller)
        {
            const PropellerOutput output = propeller_output(plane.propeller, 25.0, sea_level_density, 1.0);
            const Wrench w = propulsion_wrench(plane.propeller, 25.0, sea_level_density, 1.0);
            EXPECT_GT(output.torque, 0.0);
            EXPECT_DOUBLE_EQ(w.force_body.x, output.thrust);
            EXPECT_DOUBLE_EQ(w.moment_body.x, -output.torque);
        }

    }
}
