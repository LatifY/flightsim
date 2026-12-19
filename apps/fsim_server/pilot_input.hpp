#pragma once

#include "fsim/controls.hpp"
#include "fsim/net/protocol.hpp"
#include "fsim/state.hpp"

#include <optional>

namespace fsim::server
{

    inline constexpr double max_surface_deflection = 0.35;
    inline constexpr double input_timeout = 1.0;

    Controls pilot_controls(const Controls &trim, const net::InputPayload &input) noexcept;

    Controls active_controls(const Controls &trim, const std::optional<net::InputPayload> &input, double input_age) noexcept;

    bool needs_reset(const State &state) noexcept;

}
