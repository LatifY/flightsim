#include "fsim/hil/cobs.hpp"
#include "fsim/hil/crc16.hpp"
#include "fsim/hil/frame.hpp"
#include "fsim/hil/messages.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <string_view>
#include <vector>

using namespace std;

namespace fsim::hil
{
    namespace
    {
        using Bytes = vector<byte>;

        Bytes bytes_of(initializer_list<int> values)
        {
            Bytes bytes;
            for (const int value : values)
            {
                bytes.push_back(static_cast<byte>(value));
            }
            return bytes;
        }

        Bytes counting(int first, int count)
        {
            Bytes bytes;
            for (int i = 0; i < count; ++i)
            {
                bytes.push_back(static_cast<byte>(first + i));
            }
            return bytes;
        }

        Bytes encoded(const Bytes &input)
        {
            Bytes output(cobs_encoded_bound(input.size()));
            output.resize(cobs_encode(input, output).value());
            return output;
        }

        optional<Bytes> decoded(const Bytes &input)
        {
            Bytes output(input.size());
            const optional<size_t> size = cobs_decode(input, output);
            if (!size)
            {
                return nullopt;
            }
            output.resize(*size);
            return output;
        }

        optional<Frame> feed(FrameDecoder &decoder, span<const byte> bytes)
        {
            optional<Frame> last;
            for (const byte value : bytes)
            {
                if (const optional<Frame> frame = decoder.push(value))
                {
                    last = frame;
                }
            }
            return last;
        }

        SensorMessage sample_sensors()
        {
            return {
                .sensors = {.roll = 0.1f, .pitch = -0.05f, .roll_rate = 0.0f, .airspeed = 25.0f, .altitude = 100.0f, .course = 1.5f},
                .mode = AutopilotMode::hold,
                .targets = {.altitude = 120.0f, .course = -1.0f, .airspeed = 27.0f},
            };
        }

        TEST(Crc16, MatchesThePublishedCheckValue)
        {
            constexpr string_view text = "123456789";
            EXPECT_EQ(crc16(as_bytes(span(text))), 0x29B1);
        }

        TEST(Cobs, MatchesKnownVectors)
        {
            EXPECT_EQ(encoded({}), bytes_of({0x01}));
            EXPECT_EQ(encoded(bytes_of({0x00})), bytes_of({0x01, 0x01}));
            EXPECT_EQ(encoded(bytes_of({0x11, 0x22, 0x00, 0x33})), bytes_of({0x03, 0x11, 0x22, 0x02, 0x33}));
            EXPECT_EQ(encoded(bytes_of({0x11, 0x00, 0x00, 0x00})), bytes_of({0x02, 0x11, 0x01, 0x01, 0x01}));
        }

        TEST(Cobs, HandlesTheFullBlockBoundary)
        {
            Bytes full = encoded(counting(1, 254));
            EXPECT_EQ(full.size(), 255u);
            EXPECT_EQ(full.front(), byte{0xFF});

            const Bytes longer = encoded(counting(1, 255));
            EXPECT_EQ(longer.size(), 257u);
            EXPECT_EQ(longer[255], byte{0x02});
            EXPECT_EQ(longer[256], byte{0xFF});
        }

        TEST(Cobs, RandomDataRoundTripsWithoutZeros)
        {
            mt19937 random{7};
            uniform_int_distribution<int> size_of{0, 600};
            uniform_int_distribution<int> value_of{0, 7};
            uniform_int_distribution<int> any_of{1, 255};
            for (int i = 0; i < 500; ++i)
            {
                Bytes input(static_cast<size_t>(size_of(random)));
                for (byte &value : input)
                {
                    value = static_cast<byte>(i % 2 == 0 ? value_of(random) : any_of(random));
                }
                const Bytes wire = encoded(input);
                EXPECT_EQ(ranges::count(wire, byte{0}), 0);
                EXPECT_EQ(decoded(wire), input);
            }
        }

        TEST(Cobs, RejectsCodesThatPointPastTheEnd)
        {
            EXPECT_FALSE(decoded(bytes_of({0x05, 0x11})));
            EXPECT_FALSE(decoded(bytes_of({0x03, 0x11, 0x00})));
        }

        TEST(FrameDecoder, RecoversTheMessage)
        {
            FrameDecoder decoder;
            const optional<Frame> frame = feed(decoder, encode_frame(to_frame(0xBEEF, sample_sensors())).data());
            ASSERT_TRUE(frame);
            EXPECT_EQ(frame->sequence, 0xBEEF);
            const optional<SensorMessage> message = to_sensors(*frame);
            ASSERT_TRUE(message);
            EXPECT_EQ(message->sensors.roll, 0.1f);
            EXPECT_EQ(message->sensors.course, 1.5f);
            EXPECT_EQ(message->mode, AutopilotMode::hold);
            EXPECT_EQ(message->targets.airspeed, 27.0f);
        }

        TEST(FrameDecoder, RejectsEverySingleBitError)
        {
            const EncodedFrame clean = encode_frame(to_frame(42, sample_sensors()));
            for (size_t bit = 0; bit < (clean.size - 1) * 8; ++bit)
            {
                EncodedFrame damaged = clean;
                damaged.bytes[bit / 8] ^= byte{1} << (bit % 8);
                FrameDecoder decoder;
                EXPECT_FALSE(feed(decoder, damaged.data())) << "bit " << bit;
                EXPECT_GE(decoder.crc_errors() + decoder.framing_errors(), 1u);
            }
        }

        TEST(FrameDecoder, ResynchronizesAfterALostByte)
        {
            const EncodedFrame frame = encode_frame(to_frame(1, sample_sensors()));
            FrameDecoder decoder;
            EXPECT_FALSE(feed(decoder, frame.data().subspan(5)));
            EXPECT_TRUE(feed(decoder, frame.data()));
            EXPECT_EQ(decoder.crc_errors() + decoder.framing_errors(), 1u);
        }

        TEST(FrameDecoder, DropsAnEndlessStreamWithoutADelimiter)
        {
            FrameDecoder decoder;
            EXPECT_FALSE(feed(decoder, Bytes(1000, byte{0x55})));
            EXPECT_FALSE(decoder.push(frame_delimiter));
            EXPECT_EQ(decoder.framing_errors(), 1u);
            EXPECT_TRUE(feed(decoder, encode_frame(to_frame(1, sample_sensors())).data()));
        }

        TEST(Messages, CommandAndGainsRoundTrip)
        {
            const CommandMessage command{.command = {-0.1f, 0.2f, 0.01f, 0.8f}, .step_micros = 70000, .receive_errors = 3};
            const optional<CommandMessage> command_back = to_command(to_frame(1, command));
            ASSERT_TRUE(command_back);
            EXPECT_EQ(command_back->command.throttle, 0.8f);
            EXPECT_EQ(command_back->step_micros, 70000u);
            EXPECT_EQ(command_back->receive_errors, 3);

            AutopilotGains gains;
            gains.roll.kp = 1.5f;
            gains.airspeed.output_max = 0.25f;
            gains.trim.throttle = 0.774f;
            gains.trim_pitch = 0.054f;
            const optional<AutopilotGains> gains_back = to_gains(to_frame(2, gains));
            ASSERT_TRUE(gains_back);
            EXPECT_EQ(gains_back->roll.kp, 1.5f);
            EXPECT_EQ(gains_back->airspeed.output_max, 0.25f);
            EXPECT_EQ(gains_back->trim.throttle, 0.774f);
            EXPECT_EQ(gains_back->trim_pitch, 0.054f);
            EXPECT_FALSE(to_command(to_frame(2, gains)));
        }

        TEST(Messages, UnknownAutopilotModeIsRejected)
        {
            Frame frame = to_frame(1, sample_sensors());
            frame.payload[32] = byte{9};
            EXPECT_FALSE(to_sensors(frame));
        }

    }
}
