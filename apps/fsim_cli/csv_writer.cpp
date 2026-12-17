#include "csv_writer.hpp"

#include "fsim/aero.hpp"
#include "fsim/airplane.hpp"

#include <format>
#include <numbers>

using namespace std;

namespace fsim::cli
{
    namespace
    {
        constexpr double degrees_per_radian = 180.0 / numbers::pi;

        double degrees(double radians)
        {
            return radians * degrees_per_radian;
        }
    }

    void write_csv_header(ostream &out)
    {
        out << "time_s,north_m,east_m,altitude_m,airspeed_mps,alpha_deg,beta_deg,"
               "roll_deg,pitch_deg,yaw_deg,p_dps,q_dps,r_dps,elevator_deg,throttle\n";
    }

    void write_csv_row(ostream &out, double time, const State &state, const Controls &controls)
    {
        const AirData air = air_data(state.velocity_body, 0.0);
        const EulerAngles angles = euler_angles(state.attitude);
        const Vec3 &rates = state.angular_velocity_body;
        out << format("{:.3f},{:.3f},{:.3f},{:.3f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f}\n",
                      time, state.position_ned.x, state.position_ned.y, altitude(state), air.airspeed,
                      degrees(air.alpha), degrees(air.beta), degrees(angles.roll), degrees(angles.pitch), degrees(angles.yaw),
                      degrees(rates.x), degrees(rates.y), degrees(rates.z), degrees(controls.elevator), controls.throttle);
    }

}
