#include "udp_socket.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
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

        bool make_non_blocking(int descriptor) noexcept
        {
            const int flags = fcntl(descriptor, F_GETFL, 0);
            return flags >= 0 && fcntl(descriptor, F_SETFL, flags | O_NONBLOCK) == 0;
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
        const int descriptor = socket(AF_INET, SOCK_DGRAM, 0);
        if (descriptor < 0)
        {
            return nullopt;
        }
        UdpSocket udp{descriptor};
        const sockaddr_in address = to_sockaddr({INADDR_ANY, local_port});
        if (::bind(descriptor, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0 || !make_non_blocking(descriptor))
        {
            return nullopt;
        }
        return udp;
    }

    UdpSocket::UdpSocket(int descriptor) noexcept
        : descriptor_{descriptor}
    {
    }

    UdpSocket::UdpSocket(UdpSocket &&other) noexcept
        : descriptor_{exchange(other.descriptor_, -1)}
    {
    }

    UdpSocket &UdpSocket::operator=(UdpSocket &&other) noexcept
    {
        if (this != &other)
        {
            if (descriptor_ >= 0)
            {
                close(descriptor_);
            }
            descriptor_ = exchange(other.descriptor_, -1);
        }
        return *this;
    }

    UdpSocket::~UdpSocket()
    {
        if (descriptor_ >= 0)
        {
            close(descriptor_);
        }
    }

    bool UdpSocket::send_to(const Endpoint &endpoint, span<const byte> bytes) noexcept
    {
        const sockaddr_in address = to_sockaddr(endpoint);
        const ssize_t sent = sendto(descriptor_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&address), sizeof(address));
        return sent == static_cast<ssize_t>(bytes.size());
    }

    optional<size_t> UdpSocket::receive(span<byte> buffer) noexcept
    {
        const ssize_t received = recv(descriptor_, buffer.data(), buffer.size(), 0);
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
        if (getsockname(descriptor_, reinterpret_cast<sockaddr *>(&address), &length) != 0)
        {
            return 0;
        }
        return ntohs(address.sin_port);
    }

}
