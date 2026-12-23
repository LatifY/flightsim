#include "fsim/hil/flight_controller.hpp"

#include <algorithm>

using namespace std;

namespace fsim::hil
{

    optional<EncodedFrame> FlightController::receive(byte value) noexcept
    {
        const optional<Frame> frame = decoder_.push(value);
        if (!frame)
        {
            return nullopt;
        }
        if (const optional<AutopilotGains> gains = to_gains(*frame))
        {
            autopilot_.emplace(*gains);
            last_sequence_.reset();
            return nullopt;
        }
        const optional<SensorMessage> message = to_sensors(*frame);
        if (!message)
        {
            return nullopt;
        }
        return configured() ? answer(frame->sequence, *message) : encode_frame(gains_request(frame->sequence));
    }

    EncodedFrame FlightController::answer(uint16_t sequence, const SensorMessage &message) noexcept
    {
        const float dt = elapsed_since_last(sequence);
        const CommandMessage reply{
            .command = autopilot_->step(message.mode, message.sensors, message.targets, dt),
            .step_micros = step_micros_,
            .receive_errors = static_cast<uint16_t>(receive_errors()),
        };
        return encode_frame(to_frame(sequence, reply));
    }

    float FlightController::elapsed_since_last(uint16_t sequence) noexcept
    {
        const auto periods = static_cast<uint16_t>(sequence - last_sequence_.value_or(static_cast<uint16_t>(sequence - 1)));
        last_sequence_ = sequence;
        return sensor_period * static_cast<float>(clamp<uint16_t>(periods, 1, max_bridged_periods));
    }

}
