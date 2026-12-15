#include "fsim/math/mat3.hpp"

#include "math_test_support.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {

        using test::tolerance;
        using test::vec_near;

        ::testing::AssertionResult mat_near(const Mat3 &actual, const Mat3 &expected, double tol = tolerance)
        {
            for (size_t index = 0; index < actual.elements.size(); ++index)
            {
                if (abs(actual.elements[index] - expected.elements[index]) > tol)
                {
                    return ::testing::AssertionFailure() << "element " << index << ": " << actual.elements[index]
                                                         << " != " << expected.elements[index] << " within " << tol;
                }
            }
            return ::testing::AssertionSuccess();
        }

        constexpr Mat3 sample{{2.0, -1.0, 0.5, 1.0, 3.0, -2.0, 0.0, 4.0, 1.0}};

        TEST(Mat3, IdentityLeavesVectorUnchanged)
        {
            constexpr Vec3 v{1.0, -2.0, 3.0};

            EXPECT_TRUE(vec_near(Mat3::identity() * v, v));
        }

        TEST(Mat3, ProductOfKnownMatrices)
        {
            constexpr Mat3 a{{1.0, 2.0, 0.0, 0.0, 1.0, 3.0, 4.0, 0.0, 1.0}};
            constexpr Mat3 b{{2.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0, 3.0, 2.0}};

            EXPECT_TRUE(mat_near(a * b, {{4.0, 2.0, 1.0, 1.0, 10.0, 6.0, 8.0, 3.0, 6.0}}));
        }

        TEST(Mat3, MatrixVectorProduct)
        {
            EXPECT_TRUE(vec_near(sample * Vec3{1.0, 2.0, 3.0}, {1.5, 1.0, 11.0}));
        }

        TEST(Mat3, TransposeSwapsRowsAndColumns)
        {
            const Mat3 t = transposed(sample);

            EXPECT_DOUBLE_EQ(t(0, 1), sample(1, 0));
            EXPECT_DOUBLE_EQ(t(2, 0), sample(0, 2));
            EXPECT_TRUE(mat_near(transposed(t), sample));
        }

        TEST(Mat3, DeterminantOfKnownMatrix)
        {
            EXPECT_DOUBLE_EQ(determinant(sample), 25.0);
            EXPECT_DOUBLE_EQ(determinant(Mat3::identity()), 1.0);
        }

        TEST(Mat3, InverseTimesMatrixIsIdentity)
        {
            const auto inv = inverse(sample);

            ASSERT_TRUE(inv.has_value());
            EXPECT_TRUE(mat_near(*inv * sample, Mat3::identity()));
            EXPECT_TRUE(mat_near(sample * *inv, Mat3::identity()));
        }

        TEST(Mat3, InverseOfSingularMatrixIsEmpty)
        {
            constexpr Mat3 singular{{1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 0.0, 1.0, 1.0}};

            EXPECT_FALSE(inverse(singular).has_value());
        }

        TEST(Mat3, RotationMatrixOfQuarterTurnAboutZ)
        {
            const Mat3 r = rotation_matrix(Quat::from_axis_angle({0.0, 0.0, 1.0}, numbers::pi / 2.0));

            EXPECT_TRUE(mat_near(r, {{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0}}));
        }

        TEST(Mat3, RotationMatrixMatchesQuaternionRotation)
        {
            const Quat q = Quat::from_axis_angle({1.0, -2.0, 0.5}, 0.7);
            constexpr Vec3 v{3.0, -1.0, 2.0};

            EXPECT_TRUE(vec_near(rotation_matrix(q) * v, rotate(q, v)));
        }

        TEST(Mat3, RotationMatrixIsOrthonormal)
        {
            const Mat3 r = rotation_matrix(Quat::from_axis_angle({1.0, -2.0, 0.5}, 0.7));

            EXPECT_TRUE(mat_near(r * transposed(r), Mat3::identity()));
            EXPECT_NEAR(determinant(r), 1.0, tolerance);
        }

        TEST(Mat3, InverseOfRotationIsTranspose)
        {
            const Mat3 r = rotation_matrix(Quat::from_axis_angle({1.0, -2.0, 0.5}, 0.7));
            const auto inv = inverse(r);

            ASSERT_TRUE(inv.has_value());
            EXPECT_TRUE(mat_near(*inv, transposed(r)));
        }

    }
}
