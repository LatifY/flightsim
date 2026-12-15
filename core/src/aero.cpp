#include "fsim/aero.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {
        double stall_blend(const LongitudinalCoefficients &c, double alpha)
        {
            const double below_stall = exp(-c.stall_blend_rate * (alpha - c.stall_alpha));
            const double beyond_negative_stall = exp(c.stall_blend_rate * (alpha + c.stall_alpha));
            return (1.0 + below_stall + beyond_negative_stall) / ((1.0 + below_stall) * (1.0 + beyond_negative_stall));
        }

        double flat_plate_lift(double alpha)
        {
            const double s = sin(alpha);
            return 2.0 * copysign(1.0, alpha) * s * s * cos(alpha);
        }

        double rate_scale(double length, double airspeed)
        {
            return airspeed > 0.0 ? length / (2.0 * airspeed) : 0.0;
        }

        double aspect_ratio(const Geometry &g)
        {
            return g.wing_span * g.wing_span / g.wing_area;
        }
    }

    AirData air_data(const Vec3 &velocity_body, double density) noexcept
    {
        const double airspeed = norm(velocity_body);
        const double alpha = atan2(velocity_body.z, velocity_body.x);
        const double beta = airspeed > 0.0 ? asin(clamp(velocity_body.y / airspeed, -1.0, 1.0)) : 0.0;
        return {airspeed, alpha, beta, 0.5 * density * airspeed * airspeed};
    }

    double lift_coefficient(const Aircraft &aircraft, double alpha) noexcept
    {
        const LongitudinalCoefficients &c = aircraft.longitudinal;
        const double sigma = stall_blend(c, alpha);
        return (1.0 - sigma) * (c.lift_0 + c.lift_alpha * alpha) + sigma * flat_plate_lift(alpha);
    }

    double drag_coefficient(const Aircraft &aircraft, double alpha) noexcept
    {
        const LongitudinalCoefficients &c = aircraft.longitudinal;
        const double linear_lift = c.lift_0 + c.lift_alpha * alpha;
        const double induced = linear_lift * linear_lift / (numbers::pi * c.oswald_efficiency * aspect_ratio(aircraft.geometry));
        return c.drag_parasitic + induced;
    }

    Wrench aerodynamic_wrench(const Aircraft &aircraft, const AirData &air, const Vec3 &angular_velocity_body,
                              const Controls &controls) noexcept
    {
        const Geometry &g = aircraft.geometry;
        const LongitudinalCoefficients &lon = aircraft.longitudinal;
        const LateralCoefficients &lat = aircraft.lateral;
        const double p = angular_velocity_body.x;
        const double q = angular_velocity_body.y;
        const double r = angular_velocity_body.z;
        const double q_chord = rate_scale(g.mean_chord, air.airspeed) * q;
        const double p_span = rate_scale(g.wing_span, air.airspeed) * p;
        const double r_span = rate_scale(g.wing_span, air.airspeed) * r;
        const double qbar_s = air.dynamic_pressure * g.wing_area;

        const double lift = qbar_s * (lift_coefficient(aircraft, air.alpha) + lon.lift_q * q_chord + lon.lift_elevator * controls.elevator);
        const double drag = qbar_s * (drag_coefficient(aircraft, air.alpha) + lon.drag_q * q_chord + lon.drag_elevator * controls.elevator);
        const double side = qbar_s * (lat.side_0 + lat.side_beta * air.beta + lat.side_p * p_span + lat.side_r * r_span + lat.side_aileron * controls.aileron + lat.side_rudder * controls.rudder);

        const double roll = qbar_s * g.wing_span * (lat.roll_0 + lat.roll_beta * air.beta + lat.roll_p * p_span + lat.roll_r * r_span + lat.roll_aileron * controls.aileron + lat.roll_rudder * controls.rudder);
        const double pitch = qbar_s * g.mean_chord * (lon.pitch_0 + lon.pitch_alpha * air.alpha + lon.pitch_q * q_chord + lon.pitch_elevator * controls.elevator);
        const double yaw = qbar_s * g.wing_span * (lat.yaw_0 + lat.yaw_beta * air.beta + lat.yaw_p * p_span + lat.yaw_r * r_span + lat.yaw_aileron * controls.aileron + lat.yaw_rudder * controls.rudder);

        const double ca = cos(air.alpha);
        const double sa = sin(air.alpha);
        return {
            {-drag * ca + lift * sa, side, -drag * sa - lift * ca},
            {roll, pitch, yaw},
        };
    }

    PropellerOutput propeller_output(const Propeller &propeller, double airspeed, double density, double throttle) noexcept
    {
        const double d = propeller.diameter;
        const double two_pi = 2.0 * numbers::pi;
        const double voltage = propeller.max_voltage * throttle;

        const double a = density * pow(d, 5) * propeller.torque_0 / (two_pi * two_pi);
        const double b = density * pow(d, 4) * propeller.torque_1 * airspeed / two_pi + propeller.motor_kq * propeller.motor_kv / propeller.motor_resistance;
        const double c = density * pow(d, 3) * propeller.torque_2 * airspeed * airspeed - propeller.motor_kq * voltage / propeller.motor_resistance + propeller.motor_kq * propeller.no_load_current;
        const double omega = (-b + sqrt(max(b * b - 4.0 * a * c, 0.0))) / (2.0 * a);

        const double thrust = density * pow(d, 4) * propeller.thrust_0 * omega * omega / (two_pi * two_pi) + density * pow(d, 3) * propeller.thrust_1 * airspeed * omega / two_pi + density * d * d * propeller.thrust_2 * airspeed * airspeed;
        const double torque = density * pow(d, 5) * propeller.torque_0 * omega * omega / (two_pi * two_pi) + density * pow(d, 4) * propeller.torque_1 * airspeed * omega / two_pi + density * pow(d, 3) * propeller.torque_2 * airspeed * airspeed;
        return {thrust, torque};
    }

    Wrench propulsion_wrench(const Propeller &propeller, double airspeed, double density, double throttle) noexcept
    {
        const PropellerOutput output = propeller_output(propeller, airspeed, density, throttle);
        return {{output.thrust, 0.0, 0.0}, {-output.torque, 0.0, 0.0}};
    }

}
