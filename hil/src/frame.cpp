#include "fsim/hil/frame.hpp"

#include "fsim/byte_io.hpp"
#include "fsim/hil/crc16.hpp"

#include <algorithm>
#include <utility>

using namespace std;

namespace fsim::hil
{
    namespace
    {
        bool is_known(uint8_t type) noexcept
        {
            return type >= static_cast<uint8_t>(MessageType::sensors) && type <= static_cast<uint8_t>(MessageType::gains_request);
        }
    }

    EncodedFrame encode_frame(const Frame &frame) noexcept
    {
        array<byte, max_frame_size> raw{};
        const size_t body_size = frame_header_size + frame.payload_size;
        ByteWriter header{raw};
        header.u8(static_cast<uint8_t>(frame.type));
        header.u16(frame.sequence);
        ranges::copy(frame.data(), raw.begin() + frame_header_size);
        ByteWriter checksum{span(raw).subspan(body_size)};
        checksum.u16(crc16(span(raw).first(body_size)));

        EncodedFrame encoded;
        encoded.size = cobs_encode(span(raw).first(body_size + crc_size), encoded.bytes).value_or(0);
        encoded.bytes[encoded.size++] = frame_delimiter;
        return encoded;
    }

    optional<Frame> FrameDecoder::push(byte value) noexcept
    {
        if (value == frame_delimiter)
        {
            return finish();
        }
        if (size_ == buffer_.size())
        {
            overflowed_ = true;
            return nullopt;
        }
        buffer_[size_++] = value;
        return nullopt;
    }

    optional<Frame> FrameDecoder::finish() noexcept
    {
        const size_t size = exchange(size_, 0);
        if (exchange(overflowed_, false))
        {
            ++framing_errors_;
            return nullopt;
        }
        return size == 0 ? nullopt : parse(span(buffer_).first(size));
    }

    optional<Frame> FrameDecoder::parse(span<const byte> encoded) noexcept
    {
        array<byte, max_frame_size> raw{};
        const optional<size_t> size = cobs_decode(encoded, raw);
        if (!size || *size < frame_header_size + crc_size)
        {
            ++framing_errors_;
            return nullopt;
        }
        const size_t body_size = *size - crc_size;
        ByteReader checksum{span<const byte>(raw).subspan(body_size)};
        if (checksum.u16() != crc16(span(raw).first(body_size)))
        {
            ++crc_errors_;
            return nullopt;
        }
        ByteReader header{raw};
        const uint8_t type = header.u8();
        if (!is_known(type))
        {
            ++framing_errors_;
            return nullopt;
        }
        Frame frame;
        frame.type = static_cast<MessageType>(type);
        frame.sequence = header.u16();
        frame.payload_size = body_size - frame_header_size;
        ranges::copy(span(raw).subspan(frame_header_size, frame.payload_size), frame.payload.begin());
        return frame;
    }

}
