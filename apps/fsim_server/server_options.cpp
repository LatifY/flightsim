#include "server_options.hpp"

#include <charconv>
#include <iostream>
#include <string_view>
#include <vector>

using namespace std;

namespace fsim::server
{
    namespace
    {
        constexpr string_view usage = R"(usage: fsim_server [options]

Runs the Aerosonde in real time: 200 Hz physics, 60 Hz state packets over UDP.
Pilot input packets received on the input port replace the trim controls.

options:
  --input-port <port>     UDP port for pilot input        (default 47801, 0 = any free port)
  --client <ipv4>         where state packets go          (default 127.0.0.1)
  --state-port <port>     client port for state packets   (default 47800)
  --airspeed <m/s>        trim airspeed                   (default 25)
  --altitude <m>          trim altitude                   (default 100)
  --duration <s>          stop after this much sim time   (default 0 = run until Ctrl+C)
  --hil <device>          run the autopilot on a board behind this serial port
  --baud <rate>           serial speed                    (default 921600)
  --help                  show this text
)";

        struct NumberFlag
        {
            string_view name;
            double ServerOptions::*field;
        };

        struct PortFlag
        {
            string_view name;
            uint16_t ServerOptions::*field;
        };

        constexpr NumberFlag number_flags[] = {
            {"--airspeed", &ServerOptions::airspeed},
            {"--altitude", &ServerOptions::altitude},
            {"--duration", &ServerOptions::duration},
        };

        constexpr PortFlag port_flags[] = {
            {"--input-port", &ServerOptions::input_port},
            {"--state-port", &ServerOptions::state_port},
        };

        template <typename T>
        bool parse_into(string_view text, T &value)
        {
            const auto [end, error] = from_chars(text.data(), text.data() + text.size(), value);
            return error == errc{} && end == text.data() + text.size();
        }

        optional<ServerOptions> fail(string_view message)
        {
            cerr << "fsim_server: " << message << "\n\n";
            print_server_usage(cerr);
            return nullopt;
        }

        bool apply(ServerOptions &options, string_view flag, string_view value, bool &known)
        {
            known = true;
            if (flag == "--client")
            {
                options.client = string(value);
                return true;
            }
            if (flag == "--hil")
            {
                options.hil_device = string(value);
                return !value.empty();
            }
            if (flag == "--baud")
            {
                return parse_into(value, options.baud);
            }
            for (const NumberFlag &candidate : number_flags)
            {
                if (candidate.name == flag)
                {
                    return parse_into(value, options.*candidate.field);
                }
            }
            for (const PortFlag &candidate : port_flags)
            {
                if (candidate.name == flag)
                {
                    return parse_into(value, options.*candidate.field);
                }
            }
            known = false;
            return false;
        }
    }

    optional<ServerOptions> parse_server_options(int argc, char **argv)
    {
        const vector<string_view> args(argv + 1, argv + argc);
        ServerOptions options;
        for (size_t i = 0; i < args.size(); ++i)
        {
            const string_view flag = args[i];
            if (flag == "--help")
            {
                options.show_help = true;
                return options;
            }
            if (i + 1 >= args.size())
            {
                return fail("missing value for " + string(flag));
            }
            const string_view value = args[++i];
            bool known = false;
            if (!apply(options, flag, value, known))
            {
                return fail(known ? "invalid value " + string(value) + " for " + string(flag) : "unknown option " + string(flag));
            }
        }
        if (!(options.airspeed > 0.0) || options.duration < 0.0)
        {
            return fail("invalid option values");
        }
        return options;
    }

    void print_server_usage(ostream &out)
    {
        out << usage;
    }

}
