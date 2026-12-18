#pragma once

#include "fsim/controls.hpp"
#include "fsim/net/protocol.hpp"
#include "fsim/state.hpp"

namespace fsim::server
{

    inline constexpr double max_surface_deflection = 0.35;

    Controls pilot_controls(const Controls &trim, const net::InputPayload &input) noexcept;

    bool needs_reset(const State &state) noexcept;

}
