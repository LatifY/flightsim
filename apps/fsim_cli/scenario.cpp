#include "scenario.hpp"

#include <numbers>

using namespace std;

namespace fsim::cli
{

    double doublet_offset(const Doublet &doublet, double time) noexcept
    {
        const double elapsed = time - doublet.start;
        if (elapsed < 0.0 || elapsed >= 2.0 * doublet.width)
        {
            return 0.0;
        }
        return elapsed < doublet.width ? doublet.amplitude : -doublet.amplitude;
    }

    Controls doublet_controls(const Controls &trim, const Doublet &doublet, double time) noexcept
    {
        Controls controls = trim;
        controls.elevator += doublet_offset(doublet, time);
        return controls;
    }

    AutopilotTargets autopilot_step_targets(double airspeed, double altitude, double time) noexcept
    {
        constexpr double quarter_turn = numbers::pi / 2.0;
        return {
            .altitude = static_cast<float>(time >= 5.0 ? altitude + 20.0 : altitude),
            .course = static_cast<float>(time >= 30.0 ? quarter_turn : 0.0),
            .airspeed = static_cast<float>(time >= 55.0 ? airspeed + 5.0 : airspeed),
        };
    }

}
