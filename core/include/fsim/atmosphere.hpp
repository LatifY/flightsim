#pragma once

namespace fsim
{

    struct AtmosphereSample
    {
        double temperature;
        double pressure;
        double density;
    };

    AtmosphereSample isa(double altitude) noexcept;

}
