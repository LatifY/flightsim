#include "fsim/airplane.hpp"

#include "fsim/aero.hpp"
#include "fsim/atmosphere.hpp"

using namespace std;

namespace fsim
{

    Airplane::Airplane(const Aircraft &aircraft)
        : aircraft_{aircraft}, body_{aircraft.mass, aircraft.inertia}
    {
    }

    Wrench Airplane::wrench(const State &state, const Controls &controls) const noexcept
    {
        const double density = isa(altitude(state)).density;
        const AirData air = air_data(state.velocity_body, density);
        const Wrench gravity{body_.gravity_force_body(state.attitude), {}};
        return aerodynamic_wrench(aircraft_, air, state.angular_velocity_body, controls) + propulsion_wrench(aircraft_.propeller, air.airspeed, density, controls.throttle) + gravity;
    }

    State Airplane::derivative(const State &state, const Controls &controls) const noexcept
    {
        return body_.derivative(state, wrench(state, controls));
    }

    State step(const Airplane &airplane, const State &state, const Controls &controls, double dt)
    {
        return step(airplane.body(), state, dt, [&](const State &s) { return airplane.wrench(s, controls); });
    }

    double altitude(const State &state) noexcept
    {
        return -state.position_ned.z;
    }

}
