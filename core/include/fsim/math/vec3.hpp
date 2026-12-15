#pragma once

namespace fsim
{

    struct Vec3
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};

        constexpr Vec3 &operator+=(const Vec3 &rhs) noexcept
        {
            x += rhs.x;
            y += rhs.y;
            z += rhs.z;
            return *this;
        }

        constexpr Vec3 &operator-=(const Vec3 &rhs) noexcept
        {
            x -= rhs.x;
            y -= rhs.y;
            z -= rhs.z;
            return *this;
        }

        constexpr Vec3 &operator*=(double scalar) noexcept
        {
            x *= scalar;
            y *= scalar;
            z *= scalar;
            return *this;
        }

        constexpr Vec3 &operator/=(double scalar) noexcept
        {
            x /= scalar;
            y /= scalar;
            z /= scalar;
            return *this;
        }
    };

    constexpr Vec3 operator+(Vec3 lhs, const Vec3 &rhs) noexcept
    {
        return lhs += rhs;
    }

    constexpr Vec3 operator-(Vec3 lhs, const Vec3 &rhs) noexcept
    {
        return lhs -= rhs;
    }

    constexpr Vec3 operator-(const Vec3 &v) noexcept
    {
        return {-v.x, -v.y, -v.z};
    }

    constexpr Vec3 operator*(Vec3 v, double scalar) noexcept
    {
        return v *= scalar;
    }

    constexpr Vec3 operator*(double scalar, Vec3 v) noexcept
    {
        return v *= scalar;
    }

    constexpr Vec3 operator/(Vec3 v, double scalar) noexcept
    {
        return v /= scalar;
    }

    constexpr double dot(const Vec3 &a, const Vec3 &b) noexcept
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    constexpr Vec3 cross(const Vec3 &a, const Vec3 &b) noexcept
    {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        };
    }

    constexpr double squared_norm(const Vec3 &v) noexcept
    {
        return dot(v, v);
    }

    double norm(const Vec3 &v) noexcept;
    Vec3 normalized(const Vec3 &v) noexcept;

}
