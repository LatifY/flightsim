#include "fsim/rigid_body.hpp"

#include "fsim/constants.hpp"

#include <optional>
#include <stdexcept>

using namespace std;

namespace fsim
{
    namespace
    {
        double checked_mass(double mass)
        {
            if (!(mass > 0.0))
            {
                throw invalid_argument("mass must be positive");
            }
            return mass;
        }

        Mat3 checked_inverse(const Mat3 &inertia)
        {
            const optional<Mat3> result = inverse(inertia);
            if (!result)
            {
                throw invalid_argument("inertia matrix must be invertible");
            }
            return *result;
        }

    }

    RigidBody::RigidBody(double mass, const Mat3 &inertia)
        : mass_{checked_mass(mass)}, inertia_{inertia}, inverse_inertia_{checked_inverse(inertia)}
    {
    }

    State RigidBody::derivative(const State &state, const Wrench &wrench) const noexcept
    {
        const Vec3 &velocity = state.velocity_body;
        const Vec3 &omega = state.angular_velocity_body;
        return {
            rotate(state.attitude, velocity),
            wrench.force_body / mass_ - cross(omega, velocity),
            0.5 * (state.attitude * Quat::pure(omega)),
            inverse_inertia_ * (wrench.moment_body - cross(omega, inertia_ * omega)),
        };
    }

    Vec3 RigidBody::gravity_force_body(const Quat &attitude) const noexcept
    {
        return rotate(conjugate(attitude), Vec3{0.0, 0.0, mass_ * standard_gravity});
    }

}
