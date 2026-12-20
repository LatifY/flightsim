#include "fsim/atmosphere.hpp"
#include "fsim/autopilot_design.hpp"
#include "fsim/autopilot_loop.hpp"
#include "fsim/sensors.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {

        constexpr double degree = numbers::pi / 180.0;
        constexpr TrimTarget cruise{.airspeed = 25.0, .altitude = 100.0};

        struct Fixture
        {
            Airplane airplane{aerosonde()};
            TrimPoint trim_point{*trim(airplane, cruise)};
            AutopilotGains gains{design_autopilot(linearize(airplane, trim_point), trim_point)};
        };

        const Fixture &fixture()
        {
            static const Fixture instance;
            return instance;
        }

        struct Envelope
        {
            float min{1e9f};
            float max{-1e9f};

            void add(float value)
            {
                min = std::min(min, value);
                max = std::max(max, value);
            }
        };

        struct Response
        {
            Envelope roll;
            Envelope altitude;
            Envelope signal;
            Envelope settled_signal;
        };

        State rolled(double angle)
        {
            State state = fixture().trim_point.state;
            state.attitude = state.attitude * Quat::from_axis_angle({1.0, 0.0, 0.0}, angle);
            return state;
        }

        template <typename Signal>
        Response fly(AutopilotMode mode, const AutopilotTargets &targets, const State &start, double seconds, double settle_after, Signal signal)
        {
            AutopilotLoop loop{fixture().airplane, fixture().trim_point, fixture().gains};
            loop.set_state(start);
            Response response;
            while (loop.time() < seconds)
            {
                loop.advance(mode, targets);
                const AutopilotSensors sensors = sense(loop.state());
                response.roll.add(sensors.roll);
                response.altitude.add(sensors.altitude);
                response.signal.add(signal(sensors));
                if (loop.time() >= settle_after)
                {
                    response.settled_signal.add(signal(sensors));
                }
            }
            return response;
        }

        AutopilotTargets level_flight()
        {
            return {.altitude = 100.0f, .course = 0.0f, .airspeed = 25.0f};
        }

        TEST(Autopilot, WrapsAnglesIntoPlusMinusPi)
        {
            EXPECT_NEAR(wrap_angle(numbers::pi_v<float> + 0.1f), -numbers::pi_v<float> + 0.1f, 1e-5f);
            EXPECT_NEAR(wrap_angle(-1.5f * numbers::pi_v<float>), 0.5f * numbers::pi_v<float>, 1e-5f);
            EXPECT_NEAR(wrap_angle(0.3f), 0.3f, 1e-6f);
        }

        TEST(Autopilot, OffModeFliesTheTrimControls)
        {
            Autopilot autopilot{fixture().gains};
            const SurfaceCommand command = autopilot.step(AutopilotMode::off, sense(rolled(0.5)), level_flight(), 0.01f);
            EXPECT_FLOAT_EQ(command.aileron, fixture().gains.trim.aileron);
            EXPECT_FLOAT_EQ(command.elevator, fixture().gains.trim.elevator);
            EXPECT_FLOAT_EQ(command.throttle, fixture().gains.trim.throttle);
        }

        TEST(Autopilot, LinearizationMatchesTheTextbookCoefficients)
        {
            const Aircraft aircraft = aerosonde();
            const LoopModel model = linearize(fixture().airplane, fixture().trim_point);
            const double airspeed = cruise.airspeed;
            const double pressure_force = 0.5 * isa(cruise.altitude).density * airspeed * airspeed * aircraft.geometry.wing_area;
            const Mat3 &j = aircraft.inertia;
            const double jxz = -j(0, 2);
            const double gamma = j(0, 0) * j(2, 2) - jxz * jxz;
            const double roll_aileron = (j(2, 2) / gamma) * aircraft.lateral.roll_aileron + (jxz / gamma) * aircraft.lateral.yaw_aileron;
            const double pitch_scale = pressure_force * aircraft.geometry.mean_chord / j(1, 1);

            EXPECT_NEAR(model.roll_aileron, pressure_force * aircraft.geometry.wing_span * roll_aileron, 0.01 * model.roll_aileron);
            EXPECT_NEAR(model.pitch_elevator, pitch_scale * aircraft.longitudinal.pitch_elevator, 0.01 * abs(model.pitch_elevator));
            EXPECT_NEAR(model.pitch_stiffness, -pitch_scale * aircraft.longitudinal.pitch_alpha, 0.02 * model.pitch_stiffness);
            EXPECT_GT(model.roll_damping, 0.0);
            EXPECT_GT(model.speed_throttle, 0.0);
        }

        TEST(Autopilot, WingsLevelRecoversFromABankAndStopsTheSpiral)
        {
            auto roll = [](const AutopilotSensors &s) { return s.roll; };
            const Response held = fly(AutopilotMode::wings_level, level_flight(), rolled(20.0 * degree), 120.0, 3.0, roll);
            EXPECT_LT(max(abs(held.settled_signal.min), abs(held.settled_signal.max)), static_cast<float>(1.0 * degree));
            EXPECT_GT(held.altitude.min, 99.0f);
            EXPECT_LT(held.altitude.max, 101.0f);

            const Response released = fly(AutopilotMode::off, level_flight(), rolled(5.0 * degree), 60.0, 0.0, roll);
            EXPECT_GT(max(abs(released.roll.min), abs(released.roll.max)), static_cast<float>(20.0 * degree));
        }

        TEST(Autopilot, ClimbsTwentyMetresAndHoldsTheNewAltitude)
        {
            AutopilotTargets targets = level_flight();
            targets.altitude = 120.0f;
            const Response response = fly(AutopilotMode::hold, targets, fixture().trim_point.state, 40.0, 25.0, [](const AutopilotSensors &s) { return s.altitude; });
            EXPECT_LT(response.signal.max, 122.0f);
            EXPECT_GT(response.settled_signal.min, 119.0f);
            EXPECT_LT(response.settled_signal.max, 121.0f);
            EXPECT_LT(max(abs(response.roll.min), abs(response.roll.max)), static_cast<float>(2.0 * degree));
        }

        TEST(Autopilot, TurnsNinetyDegreesWithinTheBankLimit)
        {
            AutopilotTargets targets = level_flight();
            targets.course = static_cast<float>(90.0 * degree);
            const Response response = fly(AutopilotMode::hold, targets, fixture().trim_point.state, 40.0, 15.0, [](const AutopilotSensors &s) { return s.course; });
            EXPECT_LT(response.signal.max, static_cast<float>(93.0 * degree));
            EXPECT_GT(response.settled_signal.min, static_cast<float>(88.0 * degree));
            EXPECT_LT(response.settled_signal.max, static_cast<float>(92.0 * degree));
            EXPECT_LT(response.roll.max, static_cast<float>(32.0 * degree));
            EXPECT_GT(response.altitude.min, 98.0f);
            EXPECT_LT(response.altitude.max, 102.0f);
        }

        TEST(Autopilot, SpeedsUpFiveMetresPerSecondAtConstantAltitude)
        {
            AutopilotTargets targets = level_flight();
            targets.airspeed = 30.0f;
            const Response response = fly(AutopilotMode::hold, targets, fixture().trim_point.state, 30.0, 10.0, [](const AutopilotSensors &s) { return s.airspeed; });
            EXPECT_LT(response.signal.max, 30.5f);
            EXPECT_GT(response.settled_signal.min, 29.8f);
            EXPECT_LT(response.settled_signal.max, 30.2f);
            EXPECT_GT(response.altitude.min, 99.0f);
            EXPECT_LT(response.altitude.max, 101.0f);
        }

    }
}
