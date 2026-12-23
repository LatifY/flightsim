#pragma once

#include "file_descriptor.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace fsim::server
{

    class SerialPort
    {
    public:
        static std::optional<SerialPort> open(const std::string &device, std::uint32_t baud);
        static std::optional<SerialPort> adopt(FileDescriptor descriptor);

        bool wait_readable(std::chrono::nanoseconds timeout) const noexcept;
        std::span<const std::byte> read(std::span<std::byte> buffer) noexcept;
        bool write(std::span<const std::byte> bytes) noexcept;

        bool connected() const noexcept
        {
            return connected_;
        }

    private:
        explicit SerialPort(FileDescriptor descriptor) noexcept;

        FileDescriptor descriptor_;
        bool connected_{true};
    };

}
