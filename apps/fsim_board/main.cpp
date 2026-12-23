#include "pseudo_terminal.hpp"
#include "serial_port.hpp"

#include "fsim/hil/flight_controller.hpp"

#include <array>
#include <chrono>
#include <csignal>
#include <iostream>
#include <utility>

using namespace std;
using namespace fsim;

namespace
{
    using Clock = chrono::steady_clock;

    volatile sig_atomic_t stop_requested = 0;

    void request_stop(int)
    {
        stop_requested = 1;
    }

    uint32_t micros_since(Clock::time_point start)
    {
        return static_cast<uint32_t>(chrono::duration_cast<chrono::microseconds>(Clock::now() - start).count());
    }

    void serve(server::SerialPort &port, hil::FlightController &controller)
    {
        array<byte, 256> buffer{};
        for (const byte value : port.read(buffer))
        {
            const Clock::time_point start = Clock::now();
            if (const optional<hil::EncodedFrame> reply = controller.receive(value))
            {
                controller.report_step_time(micros_since(start));
                port.write(reply->data());
            }
        }
    }
}

int main()
{
    optional<board::PseudoTerminal> terminal = board::open_pseudo_terminal();
    if (!terminal)
    {
        cerr << "fsim_board: cannot create a pseudo-terminal\n";
        return 1;
    }
    optional<server::SerialPort> port = server::SerialPort::adopt(std::move(terminal->controller));
    if (!port)
    {
        cerr << "fsim_board: cannot use the pseudo-terminal\n";
        return 1;
    }

    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);
    cout << terminal->device_path << endl;

    hil::FlightController controller;
    while (stop_requested == 0 && port->connected())
    {
        if (port->wait_readable(chrono::milliseconds{50}))
        {
            serve(*port, controller);
        }
    }
    return 0;
}
