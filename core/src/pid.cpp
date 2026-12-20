#include "fsim/pid.hpp"

#include <algorithm>

using namespace std;

namespace fsim
{

    Pid::Pid(const PidGains &gains) noexcept : gains_{gains}
    {
    }

    float Pid::update(float error, float measured_rate, float dt) noexcept
    {
        const float candidate = integral_ + error * dt;
        const float unclamped = gains_.kp * error + gains_.ki * candidate - gains_.kd * measured_rate;
        const float output = clamp(unclamped, gains_.output_min, gains_.output_max);
        const bool saturated_high = unclamped > gains_.output_max && gains_.ki * error > 0.0f;
        const bool saturated_low = unclamped < gains_.output_min && gains_.ki * error < 0.0f;
        if (!saturated_high && !saturated_low)
        {
            integral_ = candidate;
        }
        return output;
    }

    void Pid::reset() noexcept
    {
        integral_ = 0.0f;
    }

}
