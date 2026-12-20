#pragma once

#include "fsim/airplane.hpp"
#include "fsim/autopilot.hpp"
#include "fsim/trim.hpp"

namespace fsim
{

    struct LoopModel
    {
        double roll_damping;
        double roll_aileron;
        double pitch_damping;
        double pitch_stiffness;
        double pitch_elevator;
        double speed_drag;
        double speed_throttle;
    };

    struct DesignChoices
    {
        double max_aileron{0.35};
        double max_elevator{0.35};
        double roll_error_at_max_aileron{0.35};
        double pitch_error_at_max_elevator{0.175};
        double roll_damping_ratio{0.9};
        double pitch_damping_ratio{0.7};
        double course_bandwidth_separation{15.0};
        double course_damping_ratio{0.9};
        double max_bank{0.52};
        double altitude_bandwidth_separation{30.0};
        double altitude_damping_ratio{0.9};
        double max_pitch_offset{0.26};
        double speed_natural_frequency{0.5};
        double speed_damping_ratio{0.9};
    };

    LoopModel linearize(const Airplane &airplane, const TrimPoint &trim_point);
    AutopilotGains design_autopilot(const LoopModel &model, const TrimPoint &trim_point, const DesignChoices &choices = {});

}
