#include "fsim/math/quat.hpp"

#include <cmath>

using namespace std;

namespace fsim
{

    Quat Quat::from_axis_angle(const Vec3 &axis, double angle_rad) noexcept
    {
        const Vec3 unit_axis = normalized(axis);
        const double half_angle = 0.5 * angle_rad;
        const double s = sin(half_angle);
        return {cos(half_angle), unit_axis.x * s, unit_axis.y * s, unit_axis.z * s};
    }

    double norm(const Quat &q) noexcept
    {
        return sqrt(squared_norm(q));
    }

    Quat normalized(const Quat &q) noexcept
    {
        const double inverse_norm = 1.0 / norm(q);
        return {q.w * inverse_norm, q.x * inverse_norm, q.y * inverse_norm, q.z * inverse_norm};
    }

}
