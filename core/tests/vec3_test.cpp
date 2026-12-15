#include "fsim/math/vec3.hpp"

#include "math_test_support.hpp"

#include <gtest/gtest.h>

namespace fsim
{
    namespace
    {

        using test::tolerance;
        using test::vec_near;

        constexpr Vec3 unit_x{1.0, 0.0, 0.0};
        constexpr Vec3 unit_y{0.0, 1.0, 0.0};
        constexpr Vec3 unit_z{0.0, 0.0, 1.0};

        TEST(Vec3, AddsAndSubtractsComponentwise)
        {
            constexpr Vec3 a{1.0, 2.0, 3.0};
            constexpr Vec3 b{4.0, -5.0, 6.0};

            EXPECT_TRUE(vec_near(a + b, {5.0, -3.0, 9.0}));
            EXPECT_TRUE(vec_near(a - b, {-3.0, 7.0, -3.0}));
            EXPECT_TRUE(vec_near(-a, {-1.0, -2.0, -3.0}));
        }

        TEST(Vec3, ScalesByScalar)
        {
            constexpr Vec3 v{1.0, -2.0, 4.0};

            EXPECT_TRUE(vec_near(v * 2.0, {2.0, -4.0, 8.0}));
            EXPECT_TRUE(vec_near(0.5 * v, {0.5, -1.0, 2.0}));
            EXPECT_TRUE(vec_near(v / 4.0, {0.25, -0.5, 1.0}));
        }

        TEST(Vec3, DotProductOfKnownVectors)
        {
            EXPECT_DOUBLE_EQ(dot({1.0, 2.0, 3.0}, {4.0, -5.0, 6.0}), 12.0);
            EXPECT_DOUBLE_EQ(dot(unit_x, unit_y), 0.0);
        }

        TEST(Vec3, CrossProductFollowsRightHandRule)
        {
            EXPECT_TRUE(vec_near(cross(unit_x, unit_y), unit_z));
            EXPECT_TRUE(vec_near(cross(unit_y, unit_z), unit_x));
            EXPECT_TRUE(vec_near(cross(unit_z, unit_x), unit_y));
        }

        TEST(Vec3, CrossProductIsAnticommutative)
        {
            constexpr Vec3 a{1.0, 2.0, 3.0};
            constexpr Vec3 b{-4.0, 0.5, 2.0};

            EXPECT_TRUE(vec_near(cross(a, b), -cross(b, a)));
        }

        TEST(Vec3, CrossProductIsOrthogonalToBothInputs)
        {
            constexpr Vec3 a{1.0, 2.0, 3.0};
            constexpr Vec3 b{-4.0, 0.5, 2.0};
            constexpr Vec3 c = cross(a, b);

            EXPECT_NEAR(dot(c, a), 0.0, tolerance);
            EXPECT_NEAR(dot(c, b), 0.0, tolerance);
        }

        TEST(Vec3, NormOfKnownVector)
        {
            EXPECT_DOUBLE_EQ(norm({3.0, 4.0, 12.0}), 13.0);
            EXPECT_DOUBLE_EQ(squared_norm({3.0, 4.0, 12.0}), 169.0);
        }

        TEST(Vec3, NormalizedHasUnitLengthAndSameDirection)
        {
            constexpr Vec3 v{3.0, 4.0, 12.0};
            const Vec3 n = normalized(v);

            EXPECT_NEAR(norm(n), 1.0, tolerance);
            EXPECT_TRUE(vec_near(n * 13.0, v));
        }

    }
}
