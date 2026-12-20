#pragma once

namespace fsim
{

    struct PidGains
    {
        float kp{0.0f};
        float ki{0.0f};
        float kd{0.0f};
        float output_min{-1.0f};
        float output_max{1.0f};
    };

    class Pid
    {
    public:
        explicit Pid(const PidGains &gains) noexcept;

        float update(float error, float measured_rate, float dt) noexcept;
        void reset() noexcept;

        float integral() const noexcept
        {
            return integral_;
        }

    private:
        PidGains gains_;
        float integral_{0.0f};
    };

}
