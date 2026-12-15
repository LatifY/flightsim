#include "fsim/atmosphere.hpp"

#include "fsim/constants.hpp"

#include <algorithm>
#include <cmath>

using namespace std;

namespace fsim
{
    namespace
    {
        constexpr double sea_level_temperature = 288.15;
        constexpr double sea_level_pressure = 101325.0;
        constexpr double gas_constant_air = 287.05287;
        constexpr double troposphere_lapse_rate = 0.0065;
        constexpr double tropopause_altitude = 11000.0;
        constexpr double stratosphere_ceiling = 20000.0;
        constexpr double tropopause_temperature = sea_level_temperature - troposphere_lapse_rate * tropopause_altitude;

        double troposphere_pressure(double temperature)
        {
            const double exponent = standard_gravity / (gas_constant_air * troposphere_lapse_rate);
            return sea_level_pressure * pow(temperature / sea_level_temperature, exponent);
        }

        double stratosphere_pressure(double altitude)
        {
            const double scale_height = gas_constant_air * tropopause_temperature / standard_gravity;
            return troposphere_pressure(tropopause_temperature) * exp(-(altitude - tropopause_altitude) / scale_height);
        }
    }

    AtmosphereSample isa(double altitude) noexcept
    {
        const double h = clamp(altitude, 0.0, stratosphere_ceiling);
        if (h <= tropopause_altitude)
        {
            const double temperature = sea_level_temperature - troposphere_lapse_rate * h;
            const double pressure = troposphere_pressure(temperature);
            return {temperature, pressure, pressure / (gas_constant_air * temperature)};
        }
        const double pressure = stratosphere_pressure(h);
        return {tropopause_temperature, pressure, pressure / (gas_constant_air * tropopause_temperature)};
    }

}
