#pragma once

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

        UdpSocket(const UdpSocket &) = delete;
        UdpSocket &operator=(const UdpSocket &) = delete;
        UdpSocket(UdpSocket &&other) noexcept;
        UdpSocket &operator=(UdpSocket &&other) noexcept;
        ~UdpSocket();

        bool send_to(const Endpoint &endpoint, std::span<const std::byte> bytes) noexcept;
        std::optional<std::size_t> receive(std::span<std::byte> buffer) noexcept;
        std::uint16_t local_port() const noexcept;

    private:
        explicit UdpSocket(int descriptor) noexcept;

        int descriptor_{-1};
    };

}
