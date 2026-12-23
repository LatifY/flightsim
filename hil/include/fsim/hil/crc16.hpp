#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace fsim::hil
{

    std::uint16_t crc16(std::span<const std::byte> bytes) noexcept;

}
