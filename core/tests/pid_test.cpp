#include "fsim/pid.hpp"

#include <gtest/gtest.h>

using namespace std;

namespace fsim
{
    namespace
    {

        constexpr float dt = 0.01f;

        TEST(Pid, ProportionalTermScalesTheError)
        {
            Pid pid{{.kp = 2.0f}};
            EXPECT_FLOAT_EQ(pid.update(0.25f, 0.0f, dt), 0.5f);
        }

        TEST(Pid, DerivativeActsOnTheMeasuredRateNotOnTheError)
        {
            Pid pid{{.kp = 1.0f, .kd = 0.5f, .output_min = -10.0f, .output_max = 10.0f}};
            EXPECT_FLOAT_EQ(pid.update(2.0f, 0.0f, dt), 2.0f);
            EXPECT_FLOAT_EQ(pid.update(2.0f, 4.0f, dt), 0.0f);
        }

        TEST(Pid, IntegralAccumulatesErrorOverTime)
        {
            Pid pid{{.ki = 1.0f}};
            for (int i = 0; i < 50; ++i)
            {
                pid.update(0.4f, 0.0f, dt);
            }
            EXPECT_NEAR(pid.integral(), 0.2f, 1e-5f);
            EXPECT_NEAR(pid.update(0.0f, 0.0f, dt), 0.2f, 1e-5f);
        }

        TEST(Pid, ClampsTheOutput)
        {
            Pid pid{{.kp = 10.0f, .output_min = -0.3f, .output_max = 0.3f}};
            EXPECT_FLOAT_EQ(pid.update(1.0f, 0.0f, dt), 0.3f);
            EXPECT_FLOAT_EQ(pid.update(-1.0f, 0.0f, dt), -0.3f);
        }

        TEST(Pid, StopsIntegratingWhileSaturated)
        {
            Pid pid{{.kp = 1.0f, .ki = 1.0f, .output_min = -1.0f, .output_max = 1.0f}};
            for (int i = 0; i < 1000; ++i)
            {
                pid.update(5.0f, 0.0f, dt);
            }
            EXPECT_FLOAT_EQ(pid.integral(), 0.0f);
            EXPECT_LT(pid.update(-0.5f, 0.0f, dt), 0.0f);
        }

        TEST(Pid, KeepsIntegratingWhenTheErrorLeadsOutOfSaturation)
        {
            Pid pid{{.kp = 0.0f, .ki = 1.0f, .output_min = -1.0f, .output_max = 1.0f}};
            for (int i = 0; i < 200; ++i)
            {
                pid.update(1.0f, 0.0f, dt);
            }
            const float before = pid.integral();
            pid.update(-1.0f, 0.0f, dt);
            EXPECT_LT(pid.integral(), before);
        }

        TEST(Pid, ResetClearsTheIntegral)
        {
            Pid pid{{.ki = 1.0f}};
            pid.update(1.0f, 0.0f, dt);
            pid.reset();
            EXPECT_FLOAT_EQ(pid.integral(), 0.0f);
        }

    }
}
