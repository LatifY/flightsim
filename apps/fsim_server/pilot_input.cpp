#include "pilot_input.hpp"

#include "fsim/airplane.hpp"

#include <algorithm>
#include <cmath>

using namespace std;

namespace fsim::server
{
    namespace
    {
        double stick(float value)
        {
            return isfinite(value) ? clamp(static_cast<double>(value), -1.0, 1.0) : 0.0;
        }

        double lever(float value)
        {
            return isfinite(value) ? clamp(static_cast<double>(value), 0.0, 1.0) : 0.0;
        }
    }

    Controls pilot_controls(const Controls &trim, const net::InputPayload &input) noexcept
    {
        return {
            .elevator = trim.elevator + max_surface_deflection * stick(input.elevator),
            .aileron = trim.aileron + max_surface_deflection * stick(input.aileron),
            .rudder = trim.rudder + max_surface_deflection * stick(input.rudder),
            .throttle = lever(input.throttle),
        };
    }

    Controls active_controls(const Controls &trim, const optional<net::InputPayload> &input, double input_age) noexcept
    {
        if (!input || input_age > input_timeout)
        {
            return trim;
        }
        return pilot_controls(trim, *input);
    }

    bool needs_reset(const State &state) noexcept
    {
        const double h = altitude(state);
        return !isfinite(h) || !isfinite(norm(state.velocity_body)) || h <= 0.0;
    }

}
