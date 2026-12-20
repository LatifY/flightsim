#pragma once

#include "fsim/autopilot.hpp"
#include "fsim/state.hpp"

namespace fsim
{

    AutopilotSensors sense(const State &state) noexcept;

}
