#include "scenario.hpp"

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

}
