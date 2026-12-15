#include "fsim/version.hpp"

using namespace std;

namespace fsim
{

    string_view version() noexcept
    {
        return FSIM_VERSION_STRING;
    }

}
