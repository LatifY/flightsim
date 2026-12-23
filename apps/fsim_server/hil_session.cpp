#include "hil_session.hpp"

using namespace std;

namespace fsim::server
{

    HilSession::HilSession(const AutopilotGains &gains) noexcept
        : gains_{gains}
    {
    }

    hil::EncodedFrame HilSession::sensor_frame(const hil::SensorMessage &message, double now) noexcept
    {
        const uint16_t sequence = ++sequence_;
        pending(sequence) = {.sequence = sequence, .sent_at = now, .waiting = true};
        ++counters_.sensors_sent;
        return hil::encode_frame(hil::to_frame(sequence, message));
    }

    hil::EncodedFrame HilSession::gains_frame() noexcept
    {
        ++counters_.gains_uploads;
        return hil::encode_frame(hil::to_frame(sequence_, gains_));
    }

    optional<hil::EncodedFrame> HilSession::receive(byte value, double now)
    {
        const optional<hil::Frame> frame = decoder_.push(value);
        if (!frame)
        {
            return nullopt;
        }
        if (frame->type == hil::MessageType::gains_request)
        {
            return gains_frame();
        }
        if (const optional<hil::CommandMessage> message = hil::to_command(*frame))
        {
            accept(*message, frame->sequence, now);
        }
        return nullopt;
    }

    optional<SurfaceCommand> HilSession::command(double now) const noexcept
    {
        return now - command_time_ <= hil_command_timeout ? command_ : nullopt;
    }

    void HilSession::accept(const hil::CommandMessage &message, uint16_t sequence, double now)
    {
        Pending &request = pending(sequence);
        if (!request.waiting || request.sequence != sequence)
        {
            return;
        }
        request.waiting = false;
        command_ = message.command;
        command_time_ = now;
        ++counters_.commands_received;
        counters_.board_receive_errors = message.receive_errors;
        round_trip_micros_.add((now - request.sent_at) * 1e6);
        if (message.step_micros > 0)
        {
            board_step_micros_.add(message.step_micros);
        }
    }

    HilSession::Pending &HilSession::pending(uint16_t sequence) noexcept
    {
        return pending_[sequence % pending_.size()];
    }

}
