#include "fixed_step_clock.hpp"

#include <cmath>

using namespace std;

namespace fsim::server
{
    namespace
    {
        constexpr double time_epsilon = 1e-9;
    }

    FixedStepClock::FixedStepClock(double step, int max_steps_per_advance) noexcept
        : step_{step}, max_steps_{max_steps_per_advance}
    {
    }

    int FixedStepClock::advance(double elapsed) noexcept
    {
        accumulator_ += elapsed;
        const int ready = static_cast<int>(floor((accumulator_ + time_epsilon) / step_));
        if (ready > max_steps_)
        {
            dropped_time_ += accumulator_ - max_steps_ * step_;
            accumulator_ = 0.0;
            return max_steps_;
        }
        accumulator_ -= ready * step_;
        return ready;
    }

    Ticker::Ticker(double period) noexcept
        : period_{period}
    {
    }

    bool Ticker::due(double time) noexcept
    {
        if (time + time_epsilon < next_)
        {
            return false;
        }
        while (next_ <= time + time_epsilon)
        {
            next_ += period_;
        }
        return true;
    }

}
