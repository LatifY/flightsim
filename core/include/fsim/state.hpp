#pragma once

#include "fsim/math/quat.hpp"
#include "fsim/math/vec3.hpp"

namespace fsim
{

    struct State
    {
        Vec3 position_ned{};
        Vec3 velocity_body{};
        Quat attitude{};
        Vec3 angular_velocity_body{};
    };

    constexpr State operator+(const State &a, const State &b) noexcept
    {
        return {
            a.position_ned + b.position_ned,
            a.velocity_body + b.velocity_body,
            a.attitude + b.attitude,
            a.angular_velocity_body + b.angular_velocity_body,
        };
    }

    constexpr State operator*(const State &s, double scalar) noexcept
    {
        return {
            s.position_ned * scalar,
            s.velocity_body * scalar,
            s.attitude * scalar,
            s.angular_velocity_body * scalar,
        };
    }

    constexpr State operator*(double scalar, const State &s) noexcept
    {
        return s * scalar;
    }

}
