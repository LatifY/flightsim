#include "udp_socket.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <utility>

using namespace std;

namespace fsim::server
{
    namespace
    {
        sockaddr_in to_sockaddr(const Endpoint &endpoint) noexcept
        {
            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_addr.s_addr = htonl(endpoint.address);
            address.sin_port = htons(endpoint.port);
            return address;
        }
    }

    optional<Endpoint> parse_endpoint(const string &ipv4, uint16_t port)
    {
        in_addr parsed{};
        if (inet_pton(AF_INET, ipv4.c_str(), &parsed) != 1)
        {
            return nullopt;
        }
        return Endpoint{ntohl(parsed.s_addr), port};
    }

    optional<UdpSocket> UdpSocket::open(uint16_t local_port)
    {
        FileDescriptor descriptor{socket(AF_INET, SOCK_DGRAM, 0)};
        const sockaddr_in address = to_sockaddr({INADDR_ANY, local_port});
        if (!descriptor.valid() || ::bind(descriptor.get(), reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0 || !make_non_blocking(descriptor))
        {
            return nullopt;
        }
        return UdpSocket{std::move(descriptor)};
    }

    UdpSocket::UdpSocket(FileDescriptor descriptor) noexcept
        : descriptor_{std::move(descriptor)}
    {
    }

    bool UdpSocket::send_to(const Endpoint &endpoint, span<const byte> bytes) noexcept
    {
        const sockaddr_in address = to_sockaddr(endpoint);
        const ssize_t sent = sendto(descriptor_.get(), bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&address), sizeof(address));
        return sent == static_cast<ssize_t>(bytes.size());
    }

    optional<size_t> UdpSocket::receive(span<byte> buffer) noexcept
    {
        const ssize_t received = recv(descriptor_.get(), buffer.data(), buffer.size(), 0);
        if (received < 0)
        {
            return nullopt;
        }
        return static_cast<size_t>(received);
    }

    uint16_t UdpSocket::local_port() const noexcept
    {
        sockaddr_in address{};
        socklen_t length = sizeof(address);
        if (getsockname(descriptor_.get(), reinterpret_cast<sockaddr *>(&address), &length) != 0)
        {
            return 0;
        }
        return ntohs(address.sin_port);
    }

}
