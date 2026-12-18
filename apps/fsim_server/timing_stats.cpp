#include "timing_stats.hpp"

#include <algorithm>
#include <cmath>

using namespace std;

namespace fsim::server
{

    void TimingStats::add(double sample)
    {
        max_ = samples_.empty() ? sample : std::max(max_, sample);
        sum_ += sample;
        samples_.push_back(sample);
    }

    double TimingStats::mean() const noexcept
    {
        return samples_.empty() ? 0.0 : sum_ / static_cast<double>(samples_.size());
    }

    double TimingStats::max() const noexcept
    {
        return max_;
    }

    double TimingStats::percentile(double fraction) const
    {
        if (samples_.empty())
        {
            return 0.0;
        }
        vector<double> sorted = samples_;
        const auto rank = static_cast<size_t>(ceil(clamp(fraction, 0.0, 1.0) * static_cast<double>(sorted.size())));
        const size_t index = rank == 0 ? 0 : rank - 1;
        nth_element(sorted.begin(), sorted.begin() + static_cast<ptrdiff_t>(index), sorted.end());
        return sorted[index];
    }

}
