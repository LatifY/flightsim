#include "fsim/math/quat.hpp"

#include "math_test_support.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {

        using test::tolerance;
        using test::vec_near;

        constexpr double half_pi = numbers::pi / 2.0;

        ::testing::AssertionResult quat_near(const Quat &actual, const Quat &expected, double tol = tolerance)
        {
            const bool close = abs(actual.w - expected.w) <= tol && abs(actual.x - expected.x) <= tol && abs(actual.y - expected.y) <= tol && abs(actual.z - expected.z) <= tol;
            if (close)
            {
                return ::testing::AssertionSuccess();
            }
            return ::testing::AssertionFailure() << "actual (" << actual.w << ", " << actual.x << ", " << actual.y << ", "
                                                 << actual.z << ") != expected (" << expected.w << ", " << expected.x
                                                 << ", " << expected.y << ", " << expected.z << ") within " << tol;
        }

        constexpr Quat i{0.0, 1.0, 0.0, 0.0};
        constexpr Quat j{0.0, 0.0, 1.0, 0.0};
        constexpr Quat k{0.0, 0.0, 0.0, 1.0};

        TEST(Quat, DefaultIsIdentity)
        {
            EXPECT_TRUE(quat_near(Quat{}, {1.0, 0.0, 0.0, 0.0}));
        }

        TEST(Quat, IdentityIsNeutralForProduct)
        {
            constexpr Quat q{0.5, -1.0, 2.0, 3.0};

            EXPECT_TRUE(quat_near(Quat::identity() * q, q));
            EXPECT_TRUE(quat_near(q * Quat::identity(), q));
        }

        TEST(Quat, BasisProductsFollowHamiltonRules)
        {
            EXPECT_TRUE(quat_near(i * i, {-1.0, 0.0, 0.0, 0.0}));
            EXPECT_TRUE(quat_near(i * j, k));
            EXPECT_TRUE(quat_near(j * k, i));
            EXPECT_TRUE(quat_near(k * i, j));
            EXPECT_TRUE(quat_near(i * j * k, {-1.0, 0.0, 0.0, 0.0}));
        }

        TEST(Quat, ProductIsNotCommutative)
        {
            EXPECT_TRUE(quat_near(j * i, {0.0, 0.0, 0.0, -1.0}));
        }

        TEST(Quat, ProductWithConjugateIsSquaredNorm)
        {
            constexpr Quat q{0.5, -1.0, 2.0, 3.0};

            EXPECT_TRUE(quat_near(q * conjugate(q), {squared_norm(q), 0.0, 0.0, 0.0}));
        }

        TEST(Quat, NormalizedHasUnitNorm)
        {
            const Quat q = normalized({0.5, -1.0, 2.0, 3.0});

            EXPECT_NEAR(norm(q), 1.0, tolerance);
        }

        TEST(Quat, FromAxisAngleNormalizesAxis)
        {
            const Quat q = Quat::from_axis_angle({0.0, 0.0, 5.0}, half_pi);

            EXPECT_NEAR(norm(q), 1.0, tolerance);
        }

        TEST(Quat, QuarterTurnAboutZMapsXToY)
        {
            const Quat q = Quat::from_axis_angle({0.0, 0.0, 1.0}, half_pi);

            EXPECT_TRUE(vec_near(rotate(q, {1.0, 0.0, 0.0}), {0.0, 1.0, 0.0}));
            EXPECT_TRUE(vec_near(rotate(q, {0.0, 1.0, 0.0}), {-1.0, 0.0, 0.0}));
            EXPECT_TRUE(vec_near(rotate(q, {0.0, 0.0, 1.0}), {0.0, 0.0, 1.0}));
        }

        TEST(Quat, RotationPreservesLength)
        {
            const Quat q = Quat::from_axis_angle({1.0, -2.0, 0.5}, 0.7);
            constexpr Vec3 v{3.0, -1.0, 2.0};

            EXPECT_NEAR(norm(rotate(q, v)), norm(v), tolerance);
        }

        TEST(Quat, ConjugateUndoesRotation)
        {
            const Quat q = Quat::from_axis_angle({1.0, -2.0, 0.5}, 0.7);
            constexpr Vec3 v{3.0, -1.0, 2.0};

            EXPECT_TRUE(vec_near(rotate(conjugate(q), rotate(q, v)), v));
        }

        TEST(Quat, ProductComposesRotationsRightToLeft)
        {
            const Quat first = Quat::from_axis_angle({0.0, 0.0, 1.0}, half_pi);
            const Quat second = Quat::from_axis_angle({1.0, 0.0, 0.0}, half_pi);
            constexpr Vec3 v{1.0, 0.0, 0.0};

            EXPECT_TRUE(vec_near(rotate(second * first, v), rotate(second, rotate(first, v))));
            EXPECT_TRUE(vec_near(rotate(second * first, v), {0.0, 0.0, 1.0}));
        }

        TEST(Quat, EulerAnglesOfSingleAxisRotations)
        {
            EXPECT_NEAR(euler_angles(Quat::from_axis_angle({1.0, 0.0, 0.0}, 0.3)).roll, 0.3, tolerance);
            EXPECT_NEAR(euler_angles(Quat::from_axis_angle({0.0, 1.0, 0.0}, -0.4)).pitch, -0.4, tolerance);
            EXPECT_NEAR(euler_angles(Quat::from_axis_angle({0.0, 0.0, 1.0}, 2.5)).yaw, 2.5, tolerance);
        }

        TEST(Quat, EulerAnglesFollowYawPitchRollOrder)
        {
            const Quat yaw = Quat::from_axis_angle({0.0, 0.0, 1.0}, 0.5);
            const Quat pitch = Quat::from_axis_angle({0.0, 1.0, 0.0}, 0.2);
            const Quat roll = Quat::from_axis_angle({1.0, 0.0, 0.0}, -0.1);
            const EulerAngles angles = euler_angles(yaw * pitch * roll);

            EXPECT_NEAR(angles.roll, -0.1, tolerance);
            EXPECT_NEAR(angles.pitch, 0.2, tolerance);
            EXPECT_NEAR(angles.yaw, 0.5, tolerance);
        }

        TEST(Quat, EulerPitchStaysFiniteAtVertical)
        {
            const EulerAngles angles = euler_angles(Quat::from_axis_angle({0.0, 1.0, 0.0}, half_pi));
            EXPECT_NEAR(angles.pitch, half_pi, 1e-6);
            EXPECT_TRUE(isfinite(angles.roll));
            EXPECT_TRUE(isfinite(angles.yaw));
        }

    }
}
