#include "fsim/hil/crc16.hpp"

using namespace std;

namespace fsim::hil
{
    namespace
    {
        constexpr uint16_t polynomial = 0x1021;
        constexpr uint16_t initial_value = 0xFFFF;
        constexpr uint16_t top_bit = 0x8000;
    }

    uint16_t crc16(span<const byte> bytes) noexcept
    {
        uint16_t crc = initial_value;
        for (const byte value : bytes)
        {
            crc = static_cast<uint16_t>(crc ^ (to_integer<unsigned>(value) << 8));
            for (int bit = 0; bit < 8; ++bit)
            {
                const unsigned shifted = static_cast<unsigned>(crc) << 1;
                crc = static_cast<uint16_t>((crc & top_bit) != 0 ? shifted ^ polynomial : shifted);
            }
        }
        return crc;
    }

}
