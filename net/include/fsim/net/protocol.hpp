#pragma once

#include "fsim/aero.hpp"
#include "fsim/controls.hpp"
#include "fsim/state.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace fsim::net
{

    inline constexpr std::uint16_t magic = 0x4653;
    inline constexpr std::uint8_t protocol_version = 2;
    inline constexpr std::size_t header_size = 16;
    inline constexpr std::size_t autopilot_block_size = 4 + 3 * 4;
    inline constexpr std::size_t state_packet_size = header_size + 20 * 4 + autopilot_block_size;
    inline constexpr std::size_t input_packet_size = header_size + 4 * 4;
    inline constexpr std::size_t autopilot_packet_size = header_size + autopilot_block_size;

    enum class PacketType : std::uint8_t
    {
        state = 1,
        input = 2,
        autopilot = 3,
    };

    struct Header
    {
        PacketType type{PacketType::state};
        std::uint32_t sequence{0};
        double sim_time{0.0};
    };

    struct AutopilotStatus
    {
        std::uint8_t mode{0};
        float target_altitude{0.0f};
        float target_course{0.0f};
        float target_airspeed{0.0f};
    };

    struct StatePayload
    {
        std::array<float, 3> position_ned{};
        std::array<float, 4> attitude{1.0f, 0.0f, 0.0f, 0.0f};
        std::array<float, 3> velocity_body{};
        std::array<float, 3> angular_velocity_body{};
        float airspeed{0.0f};
        float alpha{0.0f};
        float beta{0.0f};
        std::array<float, 4> controls{};
        AutopilotStatus autopilot{};
    };

    struct InputPayload
    {
        float elevator{0.0f};
        float aileron{0.0f};
        float rudder{0.0f};
        float throttle{0.0f};
    };

    struct StatePacket
    {
        Header header;
        StatePayload payload;
    };

    struct InputPacket
    {
        Header header;
        InputPayload payload;
    };

    struct AutopilotPacket
    {
        Header header;
        AutopilotStatus payload;
    };

    using StateBytes = std::array<std::byte, state_packet_size>;
    using InputBytes = std::array<std::byte, input_packet_size>;
    using AutopilotBytes = std::array<std::byte, autopilot_packet_size>;

    StateBytes encode(const StatePacket &packet) noexcept;
    InputBytes encode(const InputPacket &packet) noexcept;
    AutopilotBytes encode(const AutopilotPacket &packet) noexcept;

    std::optional<StatePacket> decode_state(std::span<const std::byte> bytes) noexcept;
    std::optional<InputPacket> decode_input(std::span<const std::byte> bytes) noexcept;
    std::optional<AutopilotPacket> decode_autopilot(std::span<const std::byte> bytes) noexcept;

    StatePayload make_state_payload(const State &state, const AirData &air, const Controls &controls, const AutopilotStatus &autopilot = {}) noexcept;

}
