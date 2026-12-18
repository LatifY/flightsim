#pragma once

namespace fsim::server
{

    class FixedStepClock
    {
    public:
        FixedStepClock(double step, int max_steps_per_advance) noexcept;

        int advance(double elapsed) noexcept;

        double dropped_time() const noexcept
        {
            return dropped_time_;
        }

    private:
        double step_;
        int max_steps_;
        double accumulator_{0.0};
        double dropped_time_{0.0};
    };

    class Ticker
    {
    public:
        explicit Ticker(double period) noexcept;

        bool due(double time) noexcept;

    private:
        double period_;
        double next_{0.0};
    };

}
