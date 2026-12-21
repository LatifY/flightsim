#include "fsim/net/protocol.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <span>

using namespace std;

namespace fsim::net
{
    namespace
    {

        uint8_t at(span<const byte> bytes, size_t index)
        {
            return static_cast<uint8_t>(bytes[index]);
        }

        StatePacket sample_state_packet()
        {
            return {
                {PacketType::state, 0x01020304, 12.345},
                {
                    .position_ned = {100.5f, -20.25f, -150.0f},
                    .attitude = {0.5f, 0.5f, -0.5f, 0.5f},
                    .velocity_body = {24.9f, 0.1f, 1.3f},
                    .angular_velocity_body = {0.01f, -0.02f, 0.03f},
                    .airspeed = 25.0f,
                    .alpha = 0.054f,
                    .beta = -0.001f,
                    .controls = {-0.135f, 0.006f, -0.0006f, 0.774f},
                    .autopilot = {.mode = 2, .target_altitude = 120.0f, .target_course = 1.57f, .target_airspeed = 27.0f},
                },
            };
        }

        TEST(Protocol, PacketSizesMatchTheSpecification)
        {
            EXPECT_EQ(header_size, 16u);
            EXPECT_EQ(state_packet_size, 112u);
            EXPECT_EQ(input_packet_size, 32u);
            EXPECT_EQ(autopilot_packet_size, 32u);
        }

        TEST(Protocol, HeaderIsLittleEndianFieldByField)
        {
            const StateBytes bytes = encode(sample_state_packet());
            EXPECT_EQ(at(bytes, 0), 0x53);
            EXPECT_EQ(at(bytes, 1), 0x46);
            EXPECT_EQ(at(bytes, 2), protocol_version);
            EXPECT_EQ(at(bytes, 3), 1);
            EXPECT_EQ(at(bytes, 4), 0x04);
            EXPECT_EQ(at(bytes, 5), 0x03);
            EXPECT_EQ(at(bytes, 6), 0x02);
            EXPECT_EQ(at(bytes, 7), 0x01);
        }

        TEST(Protocol, FloatsUseIeeeLittleEndianBytes)
        {
            InputPacket packet{{PacketType::input, 0, 1.0}, {.elevator = 1.0f}};
            const InputBytes bytes = encode(packet);
            EXPECT_EQ(at(bytes, 14), 0xF0);
            EXPECT_EQ(at(bytes, 15), 0x3F);
            EXPECT_EQ(at(bytes, 16), 0x00);
            EXPECT_EQ(at(bytes, 17), 0x00);
            EXPECT_EQ(at(bytes, 18), 0x80);
            EXPECT_EQ(at(bytes, 19), 0x3F);
        }

        TEST(Protocol, StatePacketRoundTrips)
        {
            const StatePacket original = sample_state_packet();
            const optional<StatePacket> decoded = decode_state(encode(original));
            ASSERT_TRUE(decoded);
            EXPECT_EQ(decoded->header.sequence, original.header.sequence);
            EXPECT_EQ(decoded->header.sim_time, original.header.sim_time);
            EXPECT_EQ(decoded->payload.position_ned, original.payload.position_ned);
            EXPECT_EQ(decoded->payload.attitude, original.payload.attitude);
            EXPECT_EQ(decoded->payload.velocity_body, original.payload.velocity_body);
            EXPECT_EQ(decoded->payload.angular_velocity_body, original.payload.angular_velocity_body);
            EXPECT_EQ(decoded->payload.airspeed, original.payload.airspeed);
            EXPECT_EQ(decoded->payload.alpha, original.payload.alpha);
            EXPECT_EQ(decoded->payload.beta, original.payload.beta);
            EXPECT_EQ(decoded->payload.controls, original.payload.controls);
            EXPECT_EQ(decoded->payload.autopilot.mode, 2u);
            EXPECT_EQ(decoded->payload.autopilot.target_altitude, 120.0f);
            EXPECT_EQ(decoded->payload.autopilot.target_course, 1.57f);
            EXPECT_EQ(decoded->payload.autopilot.target_airspeed, 27.0f);
        }

        TEST(Protocol, AutopilotBlockFollowsTheControlsWithPadding)
        {
            const StateBytes bytes = encode(sample_state_packet());
            EXPECT_EQ(at(bytes, 96), 2);
            EXPECT_EQ(at(bytes, 97), 0);
            EXPECT_EQ(at(bytes, 98), 0);
            EXPECT_EQ(at(bytes, 99), 0);
            EXPECT_EQ(at(bytes, 100), 0x00);
            EXPECT_EQ(at(bytes, 101), 0x00);
            EXPECT_EQ(at(bytes, 102), 0xF0);
            EXPECT_EQ(at(bytes, 103), 0x42);
        }

        TEST(Protocol, AutopilotPacketRoundTripsAndKeepsItsType)
        {
            const AutopilotPacket original{{PacketType::autopilot, 9, 1.5}, {.mode = 1, .target_altitude = 100.0f, .target_course = -0.5f, .target_airspeed = 25.0f}};
            const AutopilotBytes bytes = encode(original);
            EXPECT_EQ(at(bytes, 3), 3);
            const optional<AutopilotPacket> decoded = decode_autopilot(bytes);
            ASSERT_TRUE(decoded);
            EXPECT_EQ(decoded->payload.mode, 1u);
            EXPECT_EQ(decoded->payload.target_course, -0.5f);
            EXPECT_FALSE(decode_input(bytes));
            EXPECT_FALSE(decode_autopilot(encode(InputPacket{{PacketType::input, 1, 0.0}, {}})));
        }

        TEST(Protocol, InputPacketRoundTrips)
        {
            const InputPacket original{{PacketType::input, 77, 3.5}, {0.25f, -0.5f, 0.75f, 0.9f}};
            const optional<InputPacket> decoded = decode_input(encode(original));
            ASSERT_TRUE(decoded);
            EXPECT_EQ(decoded->header.sequence, 77u);
            EXPECT_EQ(decoded->header.sim_time, 3.5);
            EXPECT_EQ(decoded->payload.elevator, 0.25f);
            EXPECT_EQ(decoded->payload.aileron, -0.5f);
            EXPECT_EQ(decoded->payload.rudder, 0.75f);
            EXPECT_EQ(decoded->payload.throttle, 0.9f);
        }

        TEST(Protocol, RejectsWrongSize)
        {
            const StateBytes bytes = encode(sample_state_packet());
            EXPECT_FALSE(decode_state(span<const byte>(bytes).first(state_packet_size - 1)));
            EXPECT_FALSE(decode_input(bytes));
        }

        TEST(Protocol, RejectsWrongMagicVersionOrType)
        {
            StateBytes bad_magic = encode(sample_state_packet());
            bad_magic[0] = byte{0x00};
            EXPECT_FALSE(decode_state(bad_magic));

            StateBytes bad_version = encode(sample_state_packet());
            bad_version[2] = byte{0x7F};
            EXPECT_FALSE(decode_state(bad_version));

            StateBytes bad_type = encode(sample_state_packet());
            bad_type[3] = static_cast<byte>(PacketType::input);
            EXPECT_FALSE(decode_state(bad_type));
        }

        TEST(Protocol, StatePayloadCopiesSimulationValues)
        {
            const State state{
                .position_ned = {1.0, 2.0, -100.0},
                .velocity_body = {25.0, 0.0, 1.0},
                .attitude = Quat::from_axis_angle({0.0, 1.0, 0.0}, 0.1),
                .angular_velocity_body = {0.1, 0.2, 0.3},
            };
            const AirData air = air_data(state.velocity_body, 1.225);
            const StatePayload payload = make_state_payload(state, air, {.elevator = -0.1, .throttle = 0.8});
            EXPECT_FLOAT_EQ(payload.position_ned[2], -100.0f);
            EXPECT_FLOAT_EQ(payload.attitude[0], static_cast<float>(state.attitude.w));
            EXPECT_FLOAT_EQ(payload.attitude[2], static_cast<float>(state.attitude.y));
            EXPECT_FLOAT_EQ(payload.airspeed, static_cast<float>(air.airspeed));
            EXPECT_FLOAT_EQ(payload.alpha, static_cast<float>(air.alpha));
            EXPECT_FLOAT_EQ(payload.controls[0], -0.1f);
            EXPECT_FLOAT_EQ(payload.controls[3], 0.8f);
        }

    }
}
