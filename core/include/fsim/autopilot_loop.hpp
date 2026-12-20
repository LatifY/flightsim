#pragma once

#include "fsim/airplane.hpp"
#include "fsim/autopilot.hpp"
#include "fsim/trim.hpp"

namespace fsim
{

    inline constexpr double autopilot_physics_step = 0.005;
    inline constexpr int physics_steps_per_autopilot_update = 2;

    Controls to_controls(const SurfaceCommand &command) noexcept;

    class AutopilotLoop
    {
    public:
        AutopilotLoop(const Airplane &airplane, const TrimPoint &trim_point, const AutopilotGains &gains);

        void advance(AutopilotMode mode, const AutopilotTargets &targets);

        const State &state() const noexcept
        {
            return state_;
        }

        const Controls &controls() const noexcept
        {
            return controls_;
        }

        double time() const noexcept
        {
            return static_cast<double>(steps_) * autopilot_physics_step;
        }

        void set_state(const State &state) noexcept
        {
            state_ = state;
        }

    private:
        Airplane airplane_;
        Autopilot autopilot_;
        State state_;
        Controls controls_;
        long steps_{0};
    };

}
