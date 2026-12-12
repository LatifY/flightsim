#include "fsim/version.hpp"

namespace fsim {

std::string_view version() noexcept
{
    return FSIM_VERSION_STRING;
}

}
