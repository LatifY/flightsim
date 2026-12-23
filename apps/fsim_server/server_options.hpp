#pragma once

#include <cstdint>
#include <optional>
#include <ostream>
#include <string>

namespace fsim::server
{

    struct ServerOptions
    {
        double airspeed{25.0};
        double altitude{100.0};
        double duration{0.0};
        std::uint16_t input_port{47801};
        std::uint16_t state_port{47800};
        std::string client{"127.0.0.1"};
        std::string hil_device{};
        std::uint32_t baud{921600};
        bool show_help{false};
    };

    std::optional<ServerOptions> parse_server_options(int argc, char **argv);
    void print_server_usage(std::ostream &out);

}
