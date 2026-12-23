#include "fsim/hil/cobs.hpp"

#include <cstdint>

using namespace std;

namespace fsim::hil
{
    namespace
    {
        constexpr uint8_t full_block = 0xFF;
    }

    optional<size_t> cobs_encode(span<const byte> input, span<byte> output) noexcept
    {
        if (output.size() < cobs_encoded_bound(input.size()))
        {
            return nullopt;
        }
        size_t code_position = 0;
        size_t written = 1;
        uint8_t code = 1;
        for (size_t i = 0; i < input.size(); ++i)
        {
            if (input[i] != byte{0})
            {
                output[written++] = input[i];
                ++code;
            }
            const bool block_is_full = code == full_block && i + 1 < input.size();
            if (input[i] == byte{0} || block_is_full)
            {
                output[code_position] = byte{code};
                code_position = written++;
                code = 1;
            }
        }
        output[code_position] = byte{code};
        return written;
    }

    optional<size_t> cobs_decode(span<const byte> input, span<byte> output) noexcept
    {
        size_t read = 0;
        size_t written = 0;
        while (read < input.size())
        {
            const auto code = to_integer<uint8_t>(input[read++]);
            const size_t block = static_cast<size_t>(code) - 1;
            if (code == 0 || block > input.size() - read || block > output.size() - written)
            {
                return nullopt;
            }
            for (size_t i = 0; i < block; ++i)
            {
                if (input[read] == byte{0})
                {
                    return nullopt;
                }
                output[written++] = input[read++];
            }
            if (code != full_block && read < input.size())
            {
                if (written == output.size())
                {
                    return nullopt;
                }
                output[written++] = byte{0};
            }
        }
        return written;
    }

}
