#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace fsim
{

    static_assert(std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);

    class ByteWriter
    {
    public:
        explicit ByteWriter(std::span<std::byte> out) noexcept
            : out_{out}
        {
        }

        void u8(std::uint8_t value) noexcept
        {
            out_[offset_++] = static_cast<std::byte>(value);
        }

        void u16(std::uint16_t value) noexcept
        {
            little_endian(value, 2);
        }

        void u32(std::uint32_t value) noexcept
        {
            little_endian(value, 4);
        }

        void f32(float value) noexcept
        {
            little_endian(std::bit_cast<std::uint32_t>(value), 4);
        }

        void f64(double value) noexcept
        {
            little_endian(std::bit_cast<std::uint64_t>(value), 8);
        }

        template <std::size_t N>
        void f32s(const std::array<float, N> &values) noexcept
        {
            for (const float value : values)
            {
                f32(value);
            }
        }

    private:
        void little_endian(std::uint64_t value, int byte_count) noexcept
        {
            for (int i = 0; i < byte_count; ++i)
            {
                out_[offset_++] = static_cast<std::byte>((value >> (8 * i)) & 0xFF);
            }
        }

        std::span<std::byte> out_;
        std::size_t offset_{0};
    };

    class ByteReader
    {
    public:
        explicit ByteReader(std::span<const std::byte> in) noexcept
            : in_{in}
        {
        }

        std::uint8_t u8() noexcept
        {
            return static_cast<std::uint8_t>(in_[offset_++]);
        }

        std::uint16_t u16() noexcept
        {
            return static_cast<std::uint16_t>(little_endian(2));
        }

        std::uint32_t u32() noexcept
        {
            return static_cast<std::uint32_t>(little_endian(4));
        }

        float f32() noexcept
        {
            return std::bit_cast<float>(static_cast<std::uint32_t>(little_endian(4)));
        }

        double f64() noexcept
        {
            return std::bit_cast<double>(little_endian(8));
        }

        void skip(std::size_t count) noexcept
        {
            offset_ += count;
        }

        template <std::size_t N>
        void f32s(std::array<float, N> &values) noexcept
        {
            for (float &value : values)
            {
                value = f32();
            }
        }

    private:
        std::uint64_t little_endian(int byte_count) noexcept
        {
            std::uint64_t value = 0;
            for (int i = 0; i < byte_count; ++i)
            {
                value |= static_cast<std::uint64_t>(in_[offset_++]) << (8 * i);
            }
            return value;
        }

        std::span<const std::byte> in_;
        std::size_t offset_{0};
    };

}
