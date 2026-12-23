#pragma once

#include "fsim/hil/cobs.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace fsim::hil
{

    inline constexpr std::size_t max_payload_size = 120;
    inline constexpr std::size_t frame_header_size = 3;
    inline constexpr std::size_t crc_size = 2;
    inline constexpr std::size_t max_frame_size = frame_header_size + max_payload_size + crc_size;
    inline constexpr std::size_t max_encoded_size = cobs_encoded_bound(max_frame_size) + 1;
    inline constexpr std::byte frame_delimiter{0};

    enum class MessageType : std::uint8_t
    {
        sensors = 1,
        command = 2,
        gains = 3,
        gains_request = 4,
    };

    struct Frame
    {
        MessageType type{MessageType::sensors};
        std::uint16_t sequence{0};
        std::array<std::byte, max_payload_size> payload{};
        std::size_t payload_size{0};

        std::span<const std::byte> data() const noexcept
        {
            return std::span(payload).first(payload_size);
        }
    };

    struct EncodedFrame
    {
        std::array<std::byte, max_encoded_size> bytes{};
        std::size_t size{0};

        std::span<const std::byte> data() const noexcept
        {
            return std::span(bytes).first(size);
        }
    };

    EncodedFrame encode_frame(const Frame &frame) noexcept;

    class FrameDecoder
    {
    public:
        std::optional<Frame> push(std::byte value) noexcept;

        std::uint32_t crc_errors() const noexcept
        {
            return crc_errors_;
        }

        std::uint32_t framing_errors() const noexcept
        {
            return framing_errors_;
        }

    private:
        std::optional<Frame> finish() noexcept;
        std::optional<Frame> parse(std::span<const std::byte> encoded) noexcept;

        std::array<std::byte, max_encoded_size> buffer_{};
        std::size_t size_{0};
        bool overflowed_{false};
        std::uint32_t crc_errors_{0};
        std::uint32_t framing_errors_{0};
    };

}
