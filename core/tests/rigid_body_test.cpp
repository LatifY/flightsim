#include "fsim/rigid_body.hpp"

#include "fsim/constants.hpp"
#include "math_test_support.hpp"

#include <gtest/gtest.h>

#include <numbers>
#include <stdexcept>

using namespace std;

namespace fsim
{
    namespace
    {

        using test::tolerance;
        using test::vec_near;

        const Mat3 principal_inertia{{1.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 3.0}};

        TEST(RigidBody, RejectsNonPositiveMass)
        {
            EXPECT_THROW(RigidBody(0.0, Mat3::identity()), invalid_argument);
            EXPECT_THROW(RigidBody(-1.0, Mat3::identity()), invalid_argument);
        }

        TEST(RigidBody, RejectsSingularInertia)
        {
            const Mat3 singular{{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}};

            EXPECT_THROW(RigidBody(1.0, singular), invalid_argument);
        }

        TEST(RigidBody, GravityPointsDownWhenLevel)
        {
            const RigidBody body{2.0, Mat3::identity()};

            EXPECT_TRUE(vec_near(body.gravity_force_body(Quat::identity()), {0.0, 0.0, 2.0 * standard_gravity}));
        }

        TEST(RigidBody, GravityMovesTowardTailWhenPitchedUp)
        {
            const RigidBody body{1.0, Mat3::identity()};
            const Quat nose_up_90 = Quat::from_axis_angle({0.0, 1.0, 0.0}, numbers::pi / 2.0);

            EXPECT_TRUE(vec_near(body.gravity_force_body(nose_up_90), {-standard_gravity, 0.0, 0.0}));
        }

        TEST(RigidBody, BodyAtRestAcceleratesDownUnderGravity)
        {
            const RigidBody body{3.0, Mat3::identity()};
            const State rest{};
            const State rate = body.derivative(rest, {body.gravity_force_body(rest.attitude), {}});

            EXPECT_TRUE(vec_near(rate.position_ned, {}));
            EXPECT_TRUE(vec_near(rate.velocity_body, {0.0, 0.0, standard_gravity}));
        }

        TEST(RigidBody, PositionRateIsBodyVelocityRotatedToNed)
        {
            const RigidBody body{1.0, Mat3::identity()};
            const State heading_east{
                .velocity_body = {10.0, 0.0, 0.0},
                .attitude = Quat::from_axis_angle({0.0, 0.0, 1.0}, numbers::pi / 2.0),
            };

            EXPECT_TRUE(vec_near(body.derivative(heading_east, {}).position_ned, {0.0, 10.0, 0.0}));
        }

        TEST(RigidBody, RotatingFrameAddsOmegaCrossVelocityTerm)
        {
            const RigidBody body{1.0, Mat3::identity()};
            const State turning{
                .velocity_body = {10.0, 0.0, 0.0},
                .angular_velocity_body = {0.0, 0.0, 1.0},
            };

            EXPECT_TRUE(vec_near(body.derivative(turning, {}).velocity_body, {0.0, -10.0, 0.0}));
        }

        TEST(RigidBody, AttitudeRateIsHalfQuaternionTimesOmega)
        {
            const RigidBody body{1.0, Mat3::identity()};
            const State spinning{.angular_velocity_body = {0.0, 0.0, 2.0}};
            const Quat rate = body.derivative(spinning, {}).attitude;

            EXPECT_NEAR(rate.w, 0.0, tolerance);
            EXPECT_NEAR(rate.z, 1.0, tolerance);
        }

        TEST(RigidBody, TorqueFreeAsymmetricBodyHasGyroscopicCoupling)
        {
            const RigidBody body{1.0, principal_inertia};
            const State spinning{.angular_velocity_body = {1.0, 1.0, 0.0}};

            EXPECT_TRUE(vec_near(body.derivative(spinning, {}).angular_velocity_body, {0.0, 0.0, -1.0 / 3.0}));
        }

        TEST(RigidBody, MomentProducesAngularAccelerationThroughInverseInertia)
        {
            const RigidBody body{1.0, principal_inertia};

            EXPECT_TRUE(vec_near(body.derivative(State{}, {{}, {2.0, 2.0, 3.0}}).angular_velocity_body, {2.0, 1.0, 1.0}));
        }

    }
}
