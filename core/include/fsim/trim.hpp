#pragma once

#include "fsim/airplane.hpp"

#include <optional>

namespace fsim
{

    struct TrimTarget
    {
        double airspeed;
        double altitude;
    };

    struct TrimPoint
    {
        State state;
        Controls controls;
        double alpha;
        double beta;
        double residual;
        int iterations;
    };

    std::optional<TrimPoint> trim(const Airplane &airplane, const TrimTarget &target);

}
