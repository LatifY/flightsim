#pragma once

#include "file_descriptor.hpp"

#include <optional>
#include <string>

namespace fsim::board
{

    struct PseudoTerminal
    {
        server::FileDescriptor controller;
        server::FileDescriptor device;
        std::string device_path;
    };

    std::optional<PseudoTerminal> open_pseudo_terminal();

}
