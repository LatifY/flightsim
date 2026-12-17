#pragma once

#include "fsim/controls.hpp"
#include "fsim/state.hpp"

#include <ostream>

namespace fsim::cli
{

    void write_csv_header(std::ostream &out);
    void write_csv_row(std::ostream &out, double time, const State &state, const Controls &controls);

}
