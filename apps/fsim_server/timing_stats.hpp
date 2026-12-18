#pragma once

#include <cstddef>
#include <vector>

namespace fsim::server
{

    class TimingStats
    {
    public:
        void add(double sample);

        std::size_t count() const noexcept
        {
            return samples_.size();
        }

        double mean() const noexcept;
        double max() const noexcept;
        double percentile(double fraction) const;

    private:
        std::vector<double> samples_;
        double sum_{0.0};
        double max_{0.0};
    };

}
