#include "fsim/math/quat.hpp"

#include <algorithm>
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

    EulerAngles euler_angles(const Quat &q) noexcept
    {
        const double roll = atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        const double pitch = asin(clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
        const double yaw = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        return {roll, pitch, yaw};
    }

}
