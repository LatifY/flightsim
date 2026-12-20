#include "fsim/autopilot_loop.hpp"

#include "fsim/sensors.hpp"

using namespace std;

namespace fsim
{

    Controls to_controls(const SurfaceCommand &command) noexcept
    {
        return {
            .elevator = command.elevator,
            .aileron = command.aileron,
            .rudder = command.rudder,
            .throttle = command.throttle,
        };
    }

    AutopilotLoop::AutopilotLoop(const Airplane &airplane, const TrimPoint &trim_point, const AutopilotGains &gains)
        : airplane_{airplane}, autopilot_{gains}, state_{trim_point.state}, controls_{trim_point.controls}
    {
    }

    void AutopilotLoop::advance(AutopilotMode mode, const AutopilotTargets &targets)
    {
        if (steps_ % physics_steps_per_autopilot_update == 0)
        {
            constexpr auto update_period = static_cast<float>(autopilot_physics_step * physics_steps_per_autopilot_update);
            controls_ = to_controls(autopilot_.step(mode, sense(state_), targets, update_period));
        }
        state_ = step(airplane_, state_, controls_, autopilot_physics_step);
        ++steps_;
    }

}
