#pragma once

#include "fsim/math/quat.hpp"
#include "fsim/math/vec3.hpp"

#include <array>
#include <cstddef>
#include <optional>

namespace fsim
{

    struct Mat3
    {
        std::array<double, 9> elements{};

        static constexpr Mat3 identity() noexcept
        {
            return {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
        }

        constexpr double &operator()(std::size_t row, std::size_t col) noexcept
        {
            return elements[row * 3 + col];
        }

        constexpr double operator()(std::size_t row, std::size_t col) const noexcept
        {
            return elements[row * 3 + col];
        }
    };

    constexpr Mat3 operator*(const Mat3 &a, const Mat3 &b) noexcept
    {
        Mat3 product;
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t col = 0; col < 3; ++col)
            {
                product(row, col) = a(row, 0) * b(0, col) + a(row, 1) * b(1, col) + a(row, 2) * b(2, col);
            }
        }
        return product;
    }

    constexpr Vec3 operator*(const Mat3 &m, const Vec3 &v) noexcept
    {
        return {
            m(0, 0) * v.x + m(0, 1) * v.y + m(0, 2) * v.z,
            m(1, 0) * v.x + m(1, 1) * v.y + m(1, 2) * v.z,
            m(2, 0) * v.x + m(2, 1) * v.y + m(2, 2) * v.z,
        };
    }

    constexpr Mat3 transposed(const Mat3 &m) noexcept
    {
        Mat3 result;
        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t col = 0; col < 3; ++col)
            {
                result(row, col) = m(col, row);
            }
        }
        return result;
    }

    constexpr double determinant(const Mat3 &m) noexcept
    {
        return m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0)) + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
    }

    constexpr Mat3 rotation_matrix(const Quat &q) noexcept
    {
        const double xx = q.x * q.x;
        const double yy = q.y * q.y;
        const double zz = q.z * q.z;
        const double xy = q.x * q.y;
        const double xz = q.x * q.z;
        const double yz = q.y * q.z;
        const double wx = q.w * q.x;
        const double wy = q.w * q.y;
        const double wz = q.w * q.z;
        return {{
            1.0 - 2.0 * (yy + zz),
            2.0 * (xy - wz),
            2.0 * (xz + wy),
            2.0 * (xy + wz),
            1.0 - 2.0 * (xx + zz),
            2.0 * (yz - wx),
            2.0 * (xz - wy),
            2.0 * (yz + wx),
            1.0 - 2.0 * (xx + yy),
        }};
    }

    std::optional<Mat3> inverse(const Mat3 &m) noexcept;

}
