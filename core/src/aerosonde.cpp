#include "fsim/aircraft.hpp"

#include <numbers>

using namespace std;

namespace fsim
{
    namespace
    {
        constexpr double inch = 0.0254;

        Mat3 inertia_with_xz_coupling(double jx, double jy, double jz, double jxz)
        {
            return {{jx, 0.0, -jxz, 0.0, jy, 0.0, -jxz, 0.0, jz}};
        }

        double back_emf_constant(double kv_rpm_per_volt)
        {
            return 60.0 / (2.0 * numbers::pi * kv_rpm_per_volt);
        }
    }

    Aircraft aerosonde()
    {
        const double motor_constant = back_emf_constant(145.0);
        return {
            .mass = 11.0,
            .inertia = inertia_with_xz_coupling(0.8244, 1.135, 1.759, 0.1204),
            .geometry = {.wing_area = 0.55, .wing_span = 2.8956, .mean_chord = 0.18994},
            .longitudinal = {
                .lift_0 = 0.23,
                .lift_alpha = 5.61,
                .lift_q = 7.95,
                .lift_elevator = 0.13,
                .drag_parasitic = 0.043,
                .drag_q = 0.0,
                .drag_elevator = 0.0135,
                .pitch_0 = 0.0135,
                .pitch_alpha = -2.74,
                .pitch_q = -38.21,
                .pitch_elevator = -0.99,
                .stall_blend_rate = 50.0,
                .stall_alpha = 0.47,
                .oswald_efficiency = 0.9,
            },
            .lateral = {
                .side_0 = 0.0,
                .side_beta = -0.98,
                .side_p = 0.0,
                .side_r = 0.0,
                .side_aileron = 0.075,
                .side_rudder = 0.19,
                .roll_0 = 0.0,
                .roll_beta = -0.13,
                .roll_p = -0.51,
                .roll_r = 0.25,
                .roll_aileron = 0.17,
                .roll_rudder = 0.0024,
                .yaw_0 = 0.0,
                .yaw_beta = 0.073,
                .yaw_p = 0.069,
                .yaw_r = -0.095,
                .yaw_aileron = -0.011,
                .yaw_rudder = -0.069,
            },
            .propeller = {
                .diameter = 20.0 * inch,
                .motor_kv = motor_constant,
                .motor_kq = motor_constant,
                .motor_resistance = 0.042,
                .no_load_current = 1.5,
                .max_voltage = 3.7 * 12.0,
                .torque_0 = 0.005230,
                .torque_1 = 0.004970,
                .torque_2 = -0.01664,
                .thrust_0 = 0.09357,
                .thrust_1 = -0.06044,
                .thrust_2 = -0.1079,
            },
        };
    }

}
