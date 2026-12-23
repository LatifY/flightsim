#include "fsim/hil/messages.hpp"

#include "fsim/byte_io.hpp"

using namespace std;

namespace fsim::hil
{
    namespace
    {
        constexpr size_t float_size = 4;
        constexpr size_t sensors_size = 8 * float_size + 1 + 3 * float_size;
        constexpr size_t command_size = 4 * float_size + 4 + 2;
        constexpr size_t gains_size = 5 * 5 * float_size + 4 * float_size + float_size;
        static_assert(sensors_size <= max_payload_size && command_size <= max_payload_size && gains_size <= max_payload_size);

        Frame empty_frame(MessageType type, uint16_t sequence, size_t payload_size) noexcept
        {
            Frame frame;
            frame.type = type;
            frame.sequence = sequence;
            frame.payload_size = payload_size;
            return frame;
        }

        bool matches(const Frame &frame, MessageType type, size_t payload_size) noexcept
        {
            return frame.type == type && frame.payload_size == payload_size;
        }

        void write(ByteWriter &writer, const PidGains &gains) noexcept
        {
            writer.f32(gains.kp);
            writer.f32(gains.ki);
            writer.f32(gains.kd);
            writer.f32(gains.output_min);
            writer.f32(gains.output_max);
        }

        PidGains read_pid(ByteReader &reader) noexcept
        {
            return {.kp = reader.f32(), .ki = reader.f32(), .kd = reader.f32(), .output_min = reader.f32(), .output_max = reader.f32()};
        }

        void write(ByteWriter &writer, const SurfaceCommand &command) noexcept
        {
            writer.f32(command.elevator);
            writer.f32(command.aileron);
            writer.f32(command.rudder);
            writer.f32(command.throttle);
        }

        SurfaceCommand read_surfaces(ByteReader &reader) noexcept
        {
            return {.elevator = reader.f32(), .aileron = reader.f32(), .rudder = reader.f32(), .throttle = reader.f32()};
        }
    }

    Frame to_frame(uint16_t sequence, const SensorMessage &message) noexcept
    {
        Frame frame = empty_frame(MessageType::sensors, sequence, sensors_size);
        ByteWriter writer{frame.payload};
        const AutopilotSensors &s = message.sensors;
        for (const float value : {s.roll, s.pitch, s.roll_rate, s.pitch_rate, s.yaw_rate, s.airspeed, s.altitude, s.course})
        {
            writer.f32(value);
        }
        writer.u8(static_cast<uint8_t>(message.mode));
        writer.f32(message.targets.altitude);
        writer.f32(message.targets.course);
        writer.f32(message.targets.airspeed);
        return frame;
    }

    Frame to_frame(uint16_t sequence, const CommandMessage &message) noexcept
    {
        Frame frame = empty_frame(MessageType::command, sequence, command_size);
        ByteWriter writer{frame.payload};
        write(writer, message.command);
        writer.u32(message.step_micros);
        writer.u16(message.receive_errors);
        return frame;
    }

    Frame to_frame(uint16_t sequence, const AutopilotGains &gains) noexcept
    {
        Frame frame = empty_frame(MessageType::gains, sequence, gains_size);
        ByteWriter writer{frame.payload};
        write(writer, gains.roll);
        write(writer, gains.course);
        write(writer, gains.pitch);
        write(writer, gains.altitude);
        write(writer, gains.airspeed);
        write(writer, gains.trim);
        writer.f32(gains.trim_pitch);
        return frame;
    }

    Frame gains_request(uint16_t sequence) noexcept
    {
        return empty_frame(MessageType::gains_request, sequence, 0);
    }

    optional<SensorMessage> to_sensors(const Frame &frame) noexcept
    {
        if (!matches(frame, MessageType::sensors, sensors_size))
        {
            return nullopt;
        }
        ByteReader reader{frame.data()};
        SensorMessage message;
        AutopilotSensors &s = message.sensors;
        for (float *value : {&s.roll, &s.pitch, &s.roll_rate, &s.pitch_rate, &s.yaw_rate, &s.airspeed, &s.altitude, &s.course})
        {
            *value = reader.f32();
        }
        const uint8_t mode = reader.u8();
        if (mode > static_cast<uint8_t>(AutopilotMode::hold))
        {
            return nullopt;
        }
        message.mode = static_cast<AutopilotMode>(mode);
        message.targets = {.altitude = reader.f32(), .course = reader.f32(), .airspeed = reader.f32()};
        return message;
    }

    optional<CommandMessage> to_command(const Frame &frame) noexcept
    {
        if (!matches(frame, MessageType::command, command_size))
        {
            return nullopt;
        }
        ByteReader reader{frame.data()};
        return CommandMessage{.command = read_surfaces(reader), .step_micros = reader.u32(), .receive_errors = reader.u16()};
    }

    optional<AutopilotGains> to_gains(const Frame &frame) noexcept
    {
        if (!matches(frame, MessageType::gains, gains_size))
        {
            return nullopt;
        }
        ByteReader reader{frame.data()};
        return AutopilotGains{
            .roll = read_pid(reader),
            .course = read_pid(reader),
            .pitch = read_pid(reader),
            .altitude = read_pid(reader),
            .airspeed = read_pid(reader),
            .trim = read_surfaces(reader),
            .trim_pitch = reader.f32(),
        };
    }

}
