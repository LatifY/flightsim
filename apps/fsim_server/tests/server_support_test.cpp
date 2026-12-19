#include "fixed_step_clock.hpp"
#include "pilot_input.hpp"
#include "timing_stats.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace std;

namespace fsim::server
{
    namespace
    {

        constexpr double dt = 0.005;

        TEST(FixedStepClock, CarriesRemainderToNextAdvance)
        {
            FixedStepClock clock{dt, 20};
            EXPECT_EQ(clock.advance(0.012), 2);
            EXPECT_EQ(clock.advance(0.003), 1);
            EXPECT_EQ(clock.advance(0.004), 0);
            EXPECT_EQ(clock.advance(0.001), 1);
        }

        TEST(FixedStepClock, StepCountMatchesElapsedTimeOverManyFrames)
        {
            FixedStepClock clock{dt, 20};
            long steps = 0;
            for (int frame = 0; frame < 6000; ++frame)
            {
                steps += clock.advance(1.0 / 60.0);
            }
            EXPECT_EQ(steps, 20000);
        }

        TEST(FixedStepClock, CapsCatchUpAndDropsTheBacklog)
        {
            FixedStepClock clock{dt, 20};
            EXPECT_EQ(clock.advance(1.0), 20);
            EXPECT_NEAR(clock.dropped_time(), 0.9, 1e-12);
            EXPECT_EQ(clock.advance(0.005), 1);
        }

        TEST(Ticker, FiresSixtyTimesPerSimulatedSecondAtTwoHundredHertz)
        {
            Ticker ticker{1.0 / 60.0};
            int fired = 0;
            for (int i = 0; i < 200; ++i)
            {
                fired += ticker.due(i * dt) ? 1 : 0;
            }
            EXPECT_EQ(fired, 60);
        }

        TEST(Ticker, SkipsMissedTicksInsteadOfBursting)
        {
            Ticker ticker{0.1};
            EXPECT_TRUE(ticker.due(0.0));
            EXPECT_TRUE(ticker.due(0.55));
            EXPECT_FALSE(ticker.due(0.58));
            EXPECT_TRUE(ticker.due(0.6));
        }

        TEST(PilotInput, CentredStickKeepsTrim)
        {
            const Controls trim{.elevator = -0.13, .aileron = 0.006, .rudder = -0.0006, .throttle = 0.77};
            const Controls controls = pilot_controls(trim, {0.0f, 0.0f, 0.0f, 0.77f});
            EXPECT_DOUBLE_EQ(controls.elevator, trim.elevator);
            EXPECT_DOUBLE_EQ(controls.aileron, trim.aileron);
            EXPECT_DOUBLE_EQ(controls.rudder, trim.rudder);
            EXPECT_NEAR(controls.throttle, 0.77, 1e-6);
        }

        TEST(PilotInput, FullStickAddsMaximumDeflection)
        {
            const Controls controls = pilot_controls({}, {1.0f, -1.0f, 0.5f, 1.0f});
            EXPECT_DOUBLE_EQ(controls.elevator, max_surface_deflection);
            EXPECT_DOUBLE_EQ(controls.aileron, -max_surface_deflection);
            EXPECT_DOUBLE_EQ(controls.rudder, 0.5 * max_surface_deflection);
        }

        TEST(PilotInput, ClampsOutOfRangeAndRejectsNan)
        {
            const float nan = numeric_limits<float>::quiet_NaN();
            const Controls controls = pilot_controls({}, {5.0f, nan, -3.0f, 2.0f});
            EXPECT_DOUBLE_EQ(controls.elevator, max_surface_deflection);
            EXPECT_DOUBLE_EQ(controls.aileron, 0.0);
            EXPECT_DOUBLE_EQ(controls.rudder, -max_surface_deflection);
            EXPECT_DOUBLE_EQ(controls.throttle, 1.0);
            EXPECT_DOUBLE_EQ(pilot_controls({}, {0.0f, 0.0f, 0.0f, -1.0f}).throttle, 0.0);
        }

        TEST(PilotInput, ResetsOnGroundContactOrInvalidState)
        {
            EXPECT_FALSE(needs_reset(State{.position_ned = {0.0, 0.0, -100.0}, .velocity_body = {25.0, 0.0, 0.0}}));
            EXPECT_TRUE(needs_reset(State{.position_ned = {0.0, 0.0, 0.5}}));
            EXPECT_TRUE(needs_reset(State{.position_ned = {0.0, 0.0, -100.0}, .velocity_body = {NAN, 0.0, 0.0}}));
        }

        TEST(PilotInput, FreshInputFliesThePilotControls)
        {
            const Controls trim{.elevator = -0.13, .throttle = 0.77};
            const Controls controls = active_controls(trim, net::InputPayload{1.0f, 0.0f, 0.0f, 0.9f}, 0.5);
            EXPECT_DOUBLE_EQ(controls.elevator, trim.elevator + max_surface_deflection);
            EXPECT_NEAR(controls.throttle, 0.9, 1e-6);
        }

        TEST(PilotInput, StaleOrMissingInputFallsBackToTrim)
        {
            const Controls trim{.elevator = -0.13, .throttle = 0.77};
            const net::InputPayload full_up{-1.0f, 1.0f, 1.0f, 1.0f};
            EXPECT_DOUBLE_EQ(active_controls(trim, full_up, input_timeout + 0.01).elevator, trim.elevator);
            EXPECT_DOUBLE_EQ(active_controls(trim, full_up, input_timeout + 0.01).throttle, trim.throttle);
            EXPECT_DOUBLE_EQ(active_controls(trim, nullopt, 0.0).elevator, trim.elevator);
            EXPECT_DOUBLE_EQ(active_controls(trim, full_up, input_timeout).throttle, 1.0);
        }

        TEST(TimingStats, ReportsMeanMaxAndPercentiles)
        {
            TimingStats stats;
            for (int i = 1; i <= 100; ++i)
            {
                stats.add(i);
            }
            EXPECT_EQ(stats.count(), 100u);
            EXPECT_DOUBLE_EQ(stats.mean(), 50.5);
            EXPECT_DOUBLE_EQ(stats.max(), 100.0);
            EXPECT_DOUBLE_EQ(stats.percentile(0.5), 50.0);
            EXPECT_DOUBLE_EQ(stats.percentile(0.99), 99.0);
            EXPECT_DOUBLE_EQ(TimingStats{}.percentile(0.5), 0.0);
        }

    }
}
