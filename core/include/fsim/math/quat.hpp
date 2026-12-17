#pragma once

#include "fsim/math/vec3.hpp"

namespace fsim
{

    struct EulerAngles
    {
        double roll{0.0};
        double pitch{0.0};
        double yaw{0.0};
    };

    struct Quat
    {
        double w{1.0};
        double x{0.0};
        double y{0.0};
        double z{0.0};

        static constexpr Quat identity() noexcept
        {
            return {};
        }

        static constexpr Quat pure(const Vec3 &v) noexcept
        {
            return {0.0, v.x, v.y, v.z};
        }

        static Quat from_axis_angle(const Vec3 &axis, double angle_rad) noexcept;

        constexpr Vec3 vector_part() const noexcept
        {
            return {x, y, z};
        }
    };

    constexpr Quat operator*(const Quat &a, const Quat &b) noexcept
    {
        return {
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        };
    }

    constexpr Quat operator+(const Quat &a, const Quat &b) noexcept
    {
        return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
    }

    constexpr Quat operator*(const Quat &q, double scalar) noexcept
    {
        return {q.w * scalar, q.x * scalar, q.y * scalar, q.z * scalar};
    }

    constexpr Quat operator*(double scalar, const Quat &q) noexcept
    {
        return q * scalar;
    }

    constexpr Quat conjugate(const Quat &q) noexcept
    {
        return {q.w, -q.x, -q.y, -q.z};
    }

    constexpr double squared_norm(const Quat &q) noexcept
    {
        return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    }

    constexpr Vec3 rotate(const Quat &q, const Vec3 &v) noexcept
    {
        return (q * Quat::pure(v) * conjugate(q)).vector_part();
    }

    double norm(const Quat &q) noexcept;
    Quat normalized(const Quat &q) noexcept;
    EulerAngles euler_angles(const Quat &q) noexcept;

}
