#include "fsim/atmosphere.hpp"

#include <gtest/gtest.h>

using namespace std;

namespace fsim
{
    namespace
    {

        TEST(Atmosphere, MatchesStandardSeaLevel)
        {
            const AtmosphereSample sea_level = isa(0.0);
            EXPECT_DOUBLE_EQ(sea_level.temperature, 288.15);
            EXPECT_DOUBLE_EQ(sea_level.pressure, 101325.0);
            EXPECT_NEAR(sea_level.density, 1.225, 1e-4);
        }

        TEST(Atmosphere, MatchesStandardTropopause)
        {
            const AtmosphereSample tropopause = isa(11000.0);
            EXPECT_NEAR(tropopause.temperature, 216.65, 1e-9);
            EXPECT_NEAR(tropopause.pressure, 22632.0, 1.0);
            EXPECT_NEAR(tropopause.density, 0.3639, 1e-4);
        }

        TEST(Atmosphere, MatchesStandardStratosphere)
        {
            const AtmosphereSample stratosphere = isa(20000.0);
            EXPECT_NEAR(stratosphere.temperature, 216.65, 1e-9);
            EXPECT_NEAR(stratosphere.pressure, 5474.9, 1.0);
        }

        TEST(Atmosphere, DensityFallsWithAltitude)
        {
            double previous = isa(0.0).density;
            for (double h = 500.0; h <= 20000.0; h += 500.0)
            {
                const double current = isa(h).density;
                EXPECT_LT(current, previous) << "at " << h << " m";
                previous = current;
            }
        }

        TEST(Atmosphere, ClampsOutsideModelRange)
        {
            EXPECT_DOUBLE_EQ(isa(-50.0).density, isa(0.0).density);
            EXPECT_DOUBLE_EQ(isa(30000.0).density, isa(20000.0).density);
        }

    }
}
