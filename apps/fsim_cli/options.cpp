#include "options.hpp"

#include <charconv>
#include <iostream>
#include <string_view>
#include <vector>

using namespace std;

namespace fsim::cli
{
    namespace
    {
        constexpr string_view usage = R"(usage: fsim_cli [options]

Trims the Aerosonde for straight and level flight, applies an elevator doublet
and writes the response to a CSV file.

options:
  --airspeed <m/s>        trim airspeed               (default 25)
  --altitude <m>          trim altitude               (default 100)
  --duration <s>          simulated time              (default 60)
  --dt <s>                integration step            (default 0.005)
  --record <s>            CSV sample interval         (default 0.02)
  --doublet-start <s>     doublet start time          (default 5)
  --doublet-width <s>     width of each half          (default 1)
  --doublet-deg <deg>     elevator amplitude          (default 2)
  --output <path>         CSV file                    (default flight.csv)
  --help                  show this text
)";

        optional<double> parse_number(string_view text)
        {
            double value{};
            const auto [end, error] = from_chars(text.data(), text.data() + text.size(), value);
            if (error != errc{} || end != text.data() + text.size())
            {
                return nullopt;
            }
            return value;
        }

        struct NumericFlag
        {
            string_view name;
            double Options::*field;
        };

        constexpr NumericFlag numeric_flags[] = {
            {"--airspeed", &Options::airspeed},
            {"--altitude", &Options::altitude},
            {"--duration", &Options::duration},
            {"--dt", &Options::time_step},
            {"--record", &Options::record_interval},
            {"--doublet-start", &Options::doublet_start},
            {"--doublet-width", &Options::doublet_width},
            {"--doublet-deg", &Options::doublet_amplitude_deg},
        };

        double *numeric_field(Options &options, string_view flag)
        {
            for (const NumericFlag &candidate : numeric_flags)
            {
                if (candidate.name == flag)
                {
                    return &(options.*candidate.field);
                }
            }
            return nullptr;
        }

        bool is_valid(const Options &options)
        {
            return options.airspeed > 0.0 && options.duration > 0.0 && options.time_step > 0.0 && options.record_interval >= options.time_step && options.doublet_width > 0.0;
        }

        optional<Options> fail(string_view message)
        {
            cerr << "fsim_cli: " << message << "\n\n";
            print_usage(cerr);
            return nullopt;
        }
    }

    optional<Options> parse_options(int argc, char **argv)
    {
        const vector<string_view> args(argv + 1, argv + argc);
        Options options;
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
            if (flag == "--output")
            {
                options.output = string(value);
                continue;
            }
            double *field = numeric_field(options, flag);
            if (field == nullptr)
            {
                return fail("unknown option " + string(flag));
            }
            const optional<double> number = parse_number(value);
            if (!number)
            {
                return fail("not a number: " + string(value));
            }
            *field = *number;
        }
        if (!is_valid(options))
        {
            return fail("invalid option values");
        }
        return options;
    }

    void print_usage(ostream &out)
    {
        out << usage;
    }

}
