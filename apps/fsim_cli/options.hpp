#pragma once

#include <optional>
#include <ostream>
#include <string>

namespace fsim::cli
{

    struct Options
    {
        double airspeed{25.0};
        double altitude{100.0};
        double duration{60.0};
        double time_step{0.005};
        double record_interval{0.02};
        double doublet_start{5.0};
        double doublet_width{1.0};
        double doublet_amplitude_deg{2.0};
        std::string output{"flight.csv"};
        std::string scenario{"doublet"};
        bool show_help{false};
    };

    std::optional<Options> parse_options(int argc, char **argv);
    void print_usage(std::ostream &out);

}
