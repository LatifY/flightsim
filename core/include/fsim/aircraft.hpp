#pragma once

#include "fsim/math/mat3.hpp"

namespace fsim
{

    struct Geometry
    {
        double wing_area;
        double wing_span;
        double mean_chord;
    };

    struct LongitudinalCoefficients
    {
        double lift_0;
        double lift_alpha;
        double lift_q;
        double lift_elevator;
        double drag_parasitic;
        double drag_q;
        double drag_elevator;
        double pitch_0;
        double pitch_alpha;
        double pitch_q;
        double pitch_elevator;
        double stall_blend_rate;
        double stall_alpha;
        double oswald_efficiency;
    };

    struct LateralCoefficients
    {
        double side_0;
        double side_beta;
        double side_p;
        double side_r;
        double side_aileron;
        double side_rudder;
        double roll_0;
        double roll_beta;
        double roll_p;
        double roll_r;
        double roll_aileron;
        double roll_rudder;
        double yaw_0;
        double yaw_beta;
        double yaw_p;
        double yaw_r;
        double yaw_aileron;
        double yaw_rudder;
    };

    struct Propeller
    {
        double diameter;
        double motor_kv;
        double motor_kq;
        double motor_resistance;
        double no_load_current;
        double max_voltage;
        double torque_0;
        double torque_1;
        double torque_2;
        double thrust_0;
        double thrust_1;
        double thrust_2;
    };

    struct Aircraft
    {
        double mass;
        Mat3 inertia;
        Geometry geometry;
        LongitudinalCoefficients longitudinal;
        LateralCoefficients lateral;
        Propeller propeller;
    };

    Aircraft aerosonde();

}
