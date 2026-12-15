#pragma once

#include "fsim/aircraft.hpp"
#include "fsim/controls.hpp"
#include "fsim/rigid_body.hpp"

namespace fsim
{

    struct AirData
    {
        double airspeed;
        double alpha;
        double beta;
        double dynamic_pressure;
    };

    struct PropellerOutput
    {
        double thrust;
        double torque;
    };

    AirData air_data(const Vec3 &velocity_body, double density) noexcept;

    double lift_coefficient(const Aircraft &aircraft, double alpha) noexcept;
    double drag_coefficient(const Aircraft &aircraft, double alpha) noexcept;

    Wrench aerodynamic_wrench(const Aircraft &aircraft, const AirData &air, const Vec3 &angular_velocity_body,
                              const Controls &controls) noexcept;

    PropellerOutput propeller_output(const Propeller &propeller, double airspeed, double density, double throttle) noexcept;
    Wrench propulsion_wrench(const Propeller &propeller, double airspeed, double density, double throttle) noexcept;

}
