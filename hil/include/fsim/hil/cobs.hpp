#pragma once

#include <cstddef>
#include <optional>
#include <span>

namespace fsim::hil
{

    constexpr std::size_t cobs_encoded_bound(std::size_t size) noexcept
    {
        return size + size / 254 + 1;
    }

    std::optional<std::size_t> cobs_encode(std::span<const std::byte> input, std::span<std::byte> output) noexcept;
    std::optional<std::size_t> cobs_decode(std::span<const std::byte> input, std::span<std::byte> output) noexcept;

}
