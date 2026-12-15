#include "fsim/math/mat3.hpp"

using namespace std;

namespace fsim
{

    namespace
    {

        constexpr double cofactor(const Mat3 &m, size_t row, size_t col) noexcept
        {
            const size_t r0 = (row + 1) % 3;
            const size_t r1 = (row + 2) % 3;
            const size_t c0 = (col + 1) % 3;
            const size_t c1 = (col + 2) % 3;
            return m(r0, c0) * m(r1, c1) - m(r0, c1) * m(r1, c0);
        }

    }

    optional<Mat3> inverse(const Mat3 &m) noexcept
    {
        const double det = determinant(m);
        if (det == 0.0)
        {
            return nullopt;
        }

        Mat3 result;
        for (size_t row = 0; row < 3; ++row)
        {
            for (size_t col = 0; col < 3; ++col)
            {
                result(row, col) = cofactor(m, col, row) / det;
            }
        }
        return result;
    }

}
