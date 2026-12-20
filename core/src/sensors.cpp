#include "fsim/sensors.hpp"

#include "fsim/airplane.hpp"

#include <cmath>

using namespace std;

namespace fsim
{

    AutopilotSensors sense(const State &state) noexcept
    {
        const EulerAngles angles = euler_angles(state.attitude);
        const Vec3 velocity_ned = rotate(state.attitude, state.velocity_body);
        return {
            .roll = static_cast<float>(angles.roll),
            .pitch = static_cast<float>(angles.pitch),
            .roll_rate = static_cast<float>(state.angular_velocity_body.x),
            .pitch_rate = static_cast<float>(state.angular_velocity_body.y),
            .yaw_rate = static_cast<float>(state.angular_velocity_body.z),
            .airspeed = static_cast<float>(norm(state.velocity_body)),
            .altitude = static_cast<float>(altitude(state)),
            .course = static_cast<float>(atan2(velocity_ned.y, velocity_ned.x)),
        };
    }

}
