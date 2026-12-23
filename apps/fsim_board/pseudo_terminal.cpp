#include "pseudo_terminal.hpp"

#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>

#include <utility>

using namespace std;

namespace fsim::board
{

    optional<PseudoTerminal> open_pseudo_terminal()
    {
        server::FileDescriptor controller{posix_openpt(O_RDWR | O_NOCTTY)};
        if (!controller.valid() || grantpt(controller.get()) != 0 || unlockpt(controller.get()) != 0)
        {
            return nullopt;
        }
        const string path = ptsname(controller.get());
        server::FileDescriptor device{open(path.c_str(), O_RDWR | O_NOCTTY)};
        termios settings{};
        if (!device.valid() || tcgetattr(device.get(), &settings) != 0)
        {
            return nullopt;
        }
        cfmakeraw(&settings);
        if (tcsetattr(device.get(), TCSANOW, &settings) != 0)
        {
            return nullopt;
        }
        return PseudoTerminal{std::move(controller), std::move(device), path};
    }

}
