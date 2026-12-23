#include "flight_server.hpp"
#include "server_options.hpp"
#include "udp_socket.hpp"

#include <csignal>
#include <format>
#include <iostream>
#include <utility>

using namespace std;
using namespace fsim;
using namespace fsim::server;

namespace
{
    volatile sig_atomic_t stop_requested = 0;

    void request_stop(int)
    {
        stop_requested = 1;
    }

    int fail(const string &message)
    {
        cerr << "fsim_server: " << message << '\n';
        return 1;
    }
}

int main(int argc, char **argv)
{
    const optional<ServerOptions> options = parse_server_options(argc, argv);
    if (!options)
    {
        return 1;
    }
    if (options->show_help)
    {
        print_server_usage(cout);
        return 0;
    }

    const optional<Endpoint> client = parse_endpoint(options->client, options->state_port);
    if (!client)
    {
        return fail("not an IPv4 address: " + options->client);
    }
    optional<UdpSocket> socket = UdpSocket::open(options->input_port);
    if (!socket)
    {
        return fail(format("cannot open UDP port {}", options->input_port));
    }

    const Airplane airplane{aerosonde()};
    const optional<TrimPoint> trim_point = trim(airplane, {options->airspeed, options->altitude});
    if (!trim_point)
    {
        return fail("trim did not converge");
    }

    optional<SerialPort> board;
    if (!options->hil_device.empty())
    {
        board = SerialPort::open(options->hil_device, options->baud);
        if (!board)
        {
            return fail("cannot open serial port " + options->hil_device);
        }
    }

    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);
    cout << format("fsim_server: input on udp {}, state to {}:{}, 200 Hz physics, 60 Hz state\n",
                   socket->local_port(), options->client, options->state_port)
         << flush;

    FlightServer server{airplane, *trim_point, std::move(*socket), *client, options->duration, std::move(board)};
    server.run(stop_requested);
    return 0;
}
