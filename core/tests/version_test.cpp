#include "fsim/version.hpp"

#include <gtest/gtest.h>

TEST(Version, MatchesProjectVersion)
{
    EXPECT_EQ(fsim::version(), FSIM_EXPECTED_VERSION);
}
