#include "fsim/math/vec3.hpp"

#include <cmath>

using namespace std;

namespace fsim
{

    double norm(const Vec3 &v) noexcept
    {
        return sqrt(squared_norm(v));
    }

    Vec3 normalized(const Vec3 &v) noexcept
    {
        return v / norm(v);
    }

}
