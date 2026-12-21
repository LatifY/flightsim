#include "fsim/net/protocol.hpp"

#include <bit>
#include <limits>

using namespace std;

namespace fsim::net
{
    namespace
    {
        static_assert(numeric_limits<float>::is_iec559 && numeric_limits<double>::is_iec559);

        class ByteWriter
        {
        public:
            explicit ByteWriter(span<byte> out) noexcept
                : out_{out}
            {
            }

            void u8(uint8_t value) noexcept
            {
                out_[offset_++] = static_cast<byte>(value);
            }

            void u16(uint16_t value) noexcept
            {
                little_endian(value, 2);
            }

            void u32(uint32_t value) noexcept
            {
                little_endian(value, 4);
            }

            void f32(float value) noexcept
            {
                little_endian(bit_cast<uint32_t>(value), 4);
            }

            void f64(double value) noexcept
            {
                little_endian(bit_cast<uint64_t>(value), 8);
            }

            template <size_t N>
            void f32s(const array<float, N> &values) noexcept
            {
                for (const float value : values)
                {
                    f32(value);
                }
            }

        private:
            void little_endian(uint64_t value, int byte_count) noexcept
            {
                for (int i = 0; i < byte_count; ++i)
                {
                    out_[offset_++] = static_cast<byte>((value >> (8 * i)) & 0xFF);
                }
            }

            span<byte> out_;
            size_t offset_{0};
        };

        class ByteReader
        {
        public:
            explicit ByteReader(span<const byte> in) noexcept
                : in_{in}
            {
            }

            uint8_t u8() noexcept
            {
                return static_cast<uint8_t>(in_[offset_++]);
            }

            uint16_t u16() noexcept
            {
                return static_cast<uint16_t>(little_endian(2));
            }

            uint32_t u32() noexcept
            {
                return static_cast<uint32_t>(little_endian(4));
            }

            float f32() noexcept
            {
                return bit_cast<float>(static_cast<uint32_t>(little_endian(4)));
            }

            double f64() noexcept
            {
                return bit_cast<double>(little_endian(8));
            }

            void skip(size_t count) noexcept
            {
                offset_ += count;
            }

            template <size_t N>
            void f32s(array<float, N> &values) noexcept
            {
                for (float &value : values)
                {
                    value = f32();
                }
            }

        private:
            uint64_t little_endian(int byte_count) noexcept
            {
                uint64_t value = 0;
                for (int i = 0; i < byte_count; ++i)
                {
                    value |= static_cast<uint64_t>(in_[offset_++]) << (8 * i);
                }
                return value;
            }

            span<const byte> in_;
            size_t offset_{0};
        };

        void write_header(ByteWriter &writer, const Header &header) noexcept
        {
            writer.u16(magic);
            writer.u8(protocol_version);
            writer.u8(static_cast<uint8_t>(header.type));
            writer.u32(header.sequence);
            writer.f64(header.sim_time);
        }

        optional<Header> read_header(ByteReader &reader, PacketType expected) noexcept
        {
            const uint16_t packet_magic = reader.u16();
            const uint8_t version = reader.u8();
            const uint8_t type = reader.u8();
            if (packet_magic != magic || version != protocol_version || type != static_cast<uint8_t>(expected))
            {
                return nullopt;
            }
            const uint32_t sequence = reader.u32();
            const double sim_time = reader.f64();
            return Header{expected, sequence, sim_time};
        }

        constexpr size_t autopilot_padding = 3;

        void write_autopilot(ByteWriter &writer, const AutopilotStatus &status) noexcept
        {
            writer.u8(status.mode);
            for (size_t i = 0; i < autopilot_padding; ++i)
            {
                writer.u8(0);
            }
            writer.f32(status.target_altitude);
            writer.f32(status.target_course);
            writer.f32(status.target_airspeed);
        }

        AutopilotStatus read_autopilot(ByteReader &reader) noexcept
        {
            AutopilotStatus status;
            status.mode = reader.u8();
            reader.skip(autopilot_padding);
            status.target_altitude = reader.f32();
            status.target_course = reader.f32();
            status.target_airspeed = reader.f32();
            return status;
        }

        array<float, 3> to_floats(const Vec3 &v) noexcept
        {
            return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
        }
    }

    StateBytes encode(const StatePacket &packet) noexcept
    {
        StateBytes bytes{};
        ByteWriter writer{bytes};
        write_header(writer, {PacketType::state, packet.header.sequence, packet.header.sim_time});
        const StatePayload &p = packet.payload;
        writer.f32s(p.position_ned);
        writer.f32s(p.attitude);
        writer.f32s(p.velocity_body);
        writer.f32s(p.angular_velocity_body);
        writer.f32(p.airspeed);
        writer.f32(p.alpha);
        writer.f32(p.beta);
        writer.f32s(p.controls);
        write_autopilot(writer, p.autopilot);
        return bytes;
    }

    InputBytes encode(const InputPacket &packet) noexcept
    {
        InputBytes bytes{};
        ByteWriter writer{bytes};
        write_header(writer, {PacketType::input, packet.header.sequence, packet.header.sim_time});
        writer.f32(packet.payload.elevator);
        writer.f32(packet.payload.aileron);
        writer.f32(packet.payload.rudder);
        writer.f32(packet.payload.throttle);
        return bytes;
    }

    AutopilotBytes encode(const AutopilotPacket &packet) noexcept
    {
        AutopilotBytes bytes{};
        ByteWriter writer{bytes};
        write_header(writer, {PacketType::autopilot, packet.header.sequence, packet.header.sim_time});
        write_autopilot(writer, packet.payload);
        return bytes;
    }

    optional<StatePacket> decode_state(span<const byte> bytes) noexcept
    {
        if (bytes.size() != state_packet_size)
        {
            return nullopt;
        }
        ByteReader reader{bytes};
        const optional<Header> header = read_header(reader, PacketType::state);
        if (!header)
        {
            return nullopt;
        }
        StatePacket packet{*header, {}};
        StatePayload &p = packet.payload;
        reader.f32s(p.position_ned);
        reader.f32s(p.attitude);
        reader.f32s(p.velocity_body);
        reader.f32s(p.angular_velocity_body);
        p.airspeed = reader.f32();
        p.alpha = reader.f32();
        p.beta = reader.f32();
        reader.f32s(p.controls);
        p.autopilot = read_autopilot(reader);
        return packet;
    }

    optional<InputPacket> decode_input(span<const byte> bytes) noexcept
    {
        if (bytes.size() != input_packet_size)
        {
            return nullopt;
        }
        ByteReader reader{bytes};
        const optional<Header> header = read_header(reader, PacketType::input);
        if (!header)
        {
            return nullopt;
        }
        InputPacket packet{*header, {}};
        packet.payload.elevator = reader.f32();
        packet.payload.aileron = reader.f32();
        packet.payload.rudder = reader.f32();
        packet.payload.throttle = reader.f32();
        return packet;
    }

    optional<AutopilotPacket> decode_autopilot(span<const byte> bytes) noexcept
    {
        if (bytes.size() != autopilot_packet_size)
        {
            return nullopt;
        }
        ByteReader reader{bytes};
        const optional<Header> header = read_header(reader, PacketType::autopilot);
        if (!header)
        {
            return nullopt;
        }
        return AutopilotPacket{*header, read_autopilot(reader)};
    }

    StatePayload make_state_payload(const State &state, const AirData &air, const Controls &controls, const AutopilotStatus &autopilot) noexcept
    {
        const Quat &q = state.attitude;
        return {
            .position_ned = to_floats(state.position_ned),
            .attitude = {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)},
            .velocity_body = to_floats(state.velocity_body),
            .angular_velocity_body = to_floats(state.angular_velocity_body),
            .airspeed = static_cast<float>(air.airspeed),
            .alpha = static_cast<float>(air.alpha),
            .beta = static_cast<float>(air.beta),
            .controls = {static_cast<float>(controls.elevator), static_cast<float>(controls.aileron),
                         static_cast<float>(controls.rudder), static_cast<float>(controls.throttle)},
            .autopilot = autopilot,
        };
    }

}
