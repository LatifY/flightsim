#include "hil_session.hpp"

#include "fsim/autopilot_design.hpp"
#include "fsim/autopilot_loop.hpp"
#include "fsim/hil/flight_controller.hpp"
#include "fsim/sensors.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

using namespace std;

namespace fsim::server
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

        constexpr AutopilotTargets climb{.altitude = 120.0f, .course = 0.0f, .airspeed = 25.0f};

        hil::SensorMessage level_sensors()
        {
            return {.sensors = sense(setup().trim_point.state), .mode = AutopilotMode::hold, .targets = climb};
        }

        void deliver(HilSession &session, hil::FlightController &board, const hil::EncodedFrame &frame, double now)
        {
            for (const byte to_board : frame.data())
            {
                const optional<hil::EncodedFrame> reply = board.receive(to_board);
                if (!reply)
                {
                    continue;
                }
                for (const byte to_server : reply->data())
                {
                    if (const optional<hil::EncodedFrame> answer = session.receive(to_server, now))
                    {
                        deliver(session, board, *answer, now);
                    }
                }
            }
        }

        TEST(HilSession, UploadsGainsWhenTheBoardAsks)
        {
            HilSession session{setup().gains};
            hil::FlightController board;
            deliver(session, board, session.sensor_frame(level_sensors(), 0.0), 0.001);
            EXPECT_TRUE(board.configured());
            EXPECT_EQ(session.counters().gains_uploads, 1);
            EXPECT_FALSE(session.command(0.001));

            deliver(session, board, session.sensor_frame(level_sensors(), 0.010), 0.012);
            EXPECT_TRUE(session.command(0.012));
            EXPECT_EQ(session.counters().commands_received, 1);
            EXPECT_NEAR(session.round_trip_micros().max(), 2000.0, 1.0);
        }

        TEST(HilSession, CommandExpiresWhenTheBoardGoesSilent)
        {
            HilSession session{setup().gains};
            hil::FlightController board;
            deliver(session, board, session.gains_frame(), 0.0);
            deliver(session, board, session.sensor_frame(level_sensors(), 1.0), 1.0);
            EXPECT_TRUE(session.command(1.0 + 0.9 * hil_command_timeout));
            EXPECT_FALSE(session.command(1.0 + 1.1 * hil_command_timeout));
        }

        TEST(HilSession, IgnoresDuplicatedAndDamagedCommands)
        {
            HilSession session{setup().gains};
            hil::FlightController board;
            deliver(session, board, session.gains_frame(), 0.0);
            session.sensor_frame(level_sensors(), 0.0);
            hil::EncodedFrame command = hil::encode_frame(hil::to_frame(1, hil::CommandMessage{}));
            for (int copy = 0; copy < 2; ++copy)
            {
                for (const byte value : command.data())
                {
                    session.receive(value, 0.0);
                }
            }
            EXPECT_EQ(session.counters().commands_received, 1);

            command.bytes[5] ^= byte{0x10};
            for (const byte value : command.data())
            {
                session.receive(value, 0.0);
            }
            EXPECT_EQ(session.receive_errors(), 1u);
        }

        TEST(HilSession, BoardInTheLoopFliesLikeTheBuiltInAutopilot)
        {
            HilSession session{setup().gains};
            hil::FlightController board;
            deliver(session, board, session.gains_frame(), 0.0);
            AutopilotLoop software{setup().airplane, setup().trim_point, setup().gains};
            State state = setup().trim_point.state;
            double largest_gap = 0.0;
            for (int i = 0; i < 6000; ++i)
            {
                const double now = i * autopilot_physics_step;
                const optional<SurfaceCommand> delayed = session.command(now);
                if (i % physics_steps_per_autopilot_update == 0)
                {
                    deliver(session, board, session.sensor_frame({sense(state), AutopilotMode::hold, climb}, now), now);
                }
                state = step(setup().airplane, state, delayed ? to_controls(*delayed) : setup().trim_point.controls, autopilot_physics_step);
                software.advance(AutopilotMode::hold, climb);
                largest_gap = max(largest_gap, abs(altitude(state) - altitude(software.state())));
            }
            EXPECT_NEAR(altitude(state), 120.0, 0.2);
            EXPECT_LT(largest_gap, 0.5);
        }

    }
}
