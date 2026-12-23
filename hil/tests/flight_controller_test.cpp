#include "fsim/autopilot_design.hpp"
#include "fsim/hil/flight_controller.hpp"
#include "fsim/sensors.hpp"

#include <gtest/gtest.h>

using namespace std;

namespace fsim::hil
{
    namespace
    {

        struct Setup
        {
            Airplane airplane{aerosonde()};
            TrimPoint trim_point{*trim(airplane, {25.0, 100.0})};
            AutopilotGains gains{design_autopilot(linearize(airplane, trim_point), trim_point)};
        };

        const Setup &setup()
        {
            static const Setup instance;
            return instance;
        }

        SensorMessage climbing()
        {
            return {.sensors = sense(setup().trim_point.state), .mode = AutopilotMode::hold, .targets = {.altitude = 120.0f, .course = 0.2f, .airspeed = 26.0f}};
        }

        optional<Frame> exchange_frame(FlightController &controller, const Frame &request)
        {
            FrameDecoder decoder;
            optional<Frame> reply;
            const EncodedFrame outgoing = encode_frame(request);
            for (const byte value : outgoing.data())
            {
                if (const optional<EncodedFrame> encoded = controller.receive(value))
                {
                    for (const byte out : encoded->data())
                    {
                        if (const optional<Frame> frame = decoder.push(out))
                        {
                            reply = frame;
                        }
                    }
                }
            }
            return reply;
        }

        TEST(FlightController, AsksForGainsUntilConfigured)
        {
            FlightController controller;
            const optional<Frame> request = exchange_frame(controller, to_frame(1, climbing()));
            ASSERT_TRUE(request);
            EXPECT_EQ(request->type, MessageType::gains_request);

            EXPECT_FALSE(exchange_frame(controller, to_frame(2, setup().gains)));
            EXPECT_TRUE(controller.configured());
            const optional<Frame> reply = exchange_frame(controller, to_frame(3, climbing()));
            ASSERT_TRUE(reply);
            EXPECT_EQ(reply->type, MessageType::command);
            EXPECT_EQ(reply->sequence, 3);
        }

        TEST(FlightController, MatchesTheAutopilotBitForBit)
        {
            FlightController controller;
            exchange_frame(controller, to_frame(0, setup().gains));
            Autopilot reference{setup().gains};
            const SensorMessage message = climbing();
            for (uint16_t sequence = 1; sequence <= 200; ++sequence)
            {
                const optional<CommandMessage> reply = to_command(*exchange_frame(controller, to_frame(sequence, message)));
                const SurfaceCommand expected = reference.step(message.mode, message.sensors, message.targets, sensor_period);
                ASSERT_TRUE(reply);
                EXPECT_EQ(reply->command.elevator, expected.elevator);
                EXPECT_EQ(reply->command.aileron, expected.aileron);
                EXPECT_EQ(reply->command.throttle, expected.throttle);
            }
        }

        TEST(FlightController, BridgesLostSensorFramesWithALongerStep)
        {
            FlightController controller;
            exchange_frame(controller, to_frame(0, setup().gains));
            Autopilot reference{setup().gains};
            const SensorMessage message = climbing();
            exchange_frame(controller, to_frame(65534, message));
            reference.step(message.mode, message.sensors, message.targets, sensor_period);

            const optional<CommandMessage> reply = to_command(*exchange_frame(controller, to_frame(1, message)));
            const SurfaceCommand expected = reference.step(message.mode, message.sensors, message.targets, 3.0f * sensor_period);
            ASSERT_TRUE(reply);
            EXPECT_EQ(reply->command.throttle, expected.throttle);
        }

    }
}
