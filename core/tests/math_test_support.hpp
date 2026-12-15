#pragma once

#include "fsim/math/vec3.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace fsim::test
{

    inline constexpr double tolerance = 1e-12;

    inline ::testing::AssertionResult vec_near(const Vec3 &actual, const Vec3 &expected, double tol = tolerance)
    {
        const Vec3 diff = actual - expected;
        if (std::abs(diff.x) <= tol && std::abs(diff.y) <= tol && std::abs(diff.z) <= tol)
        {
            return ::testing::AssertionSuccess();
        }
        return ::testing::AssertionFailure()
               << "actual (" << actual.x << ", " << actual.y << ", " << actual.z << ") != expected ("
               << expected.x << ", " << expected.y << ", " << expected.z << ") within " << tol;
    }

}
