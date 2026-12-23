#pragma once

#include "file_descriptor.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace fsim::server
{

    struct Endpoint
    {
        std::uint32_t address{0};
        std::uint16_t port{0};
    };

    std::optional<Endpoint> parse_endpoint(const std::string &ipv4, std::uint16_t port);

    class UdpSocket
    {
    public:
        static std::optional<UdpSocket> open(std::uint16_t local_port);

        bool send_to(const Endpoint &endpoint, std::span<const std::byte> bytes) noexcept;
        std::optional<std::size_t> receive(std::span<std::byte> buffer) noexcept;
        std::uint16_t local_port() const noexcept;

    private:
        explicit UdpSocket(FileDescriptor descriptor) noexcept;

        FileDescriptor descriptor_;
    };

}
