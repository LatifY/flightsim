#pragma once

#include "fsim/autopilot.hpp"
#include "fsim/controls.hpp"

namespace fsim::cli
{

    struct Doublet
    {
        double start;
        double width;
        double amplitude;
    };

    double doublet_offset(const Doublet &doublet, double time) noexcept;
    Controls doublet_controls(const Controls &trim, const Doublet &doublet, double time) noexcept;

    AutopilotTargets autopilot_step_targets(double airspeed, double altitude, double time) noexcept;

}
