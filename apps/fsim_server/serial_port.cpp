#include "serial_port.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#ifdef __APPLE__
#include <IOKit/serial/ioss.h>
#endif

#include <algorithm>
#include <cerrno>
#include <utility>

using namespace std;

namespace fsim::server
{
    namespace
    {
        bool is_transient(int error) noexcept
        {
            return error == EAGAIN || error == EWOULDBLOCK || error == EINTR;
        }

        bool configure_raw(int descriptor) noexcept
        {
            termios settings{};
            if (tcgetattr(descriptor, &settings) != 0)
            {
                return false;
            }
            cfmakeraw(&settings);
            settings.c_cflag |= CLOCAL | CREAD;
            settings.c_cflag &= ~static_cast<tcflag_t>(HUPCL | CSTOPB | CRTSCTS);
            settings.c_cc[VMIN] = 0;
            settings.c_cc[VTIME] = 0;
            return tcsetattr(descriptor, TCSANOW, &settings) == 0;
        }

#ifdef __APPLE__
        bool set_speed(int descriptor, uint32_t baud) noexcept
        {
            speed_t speed = baud;
            return ioctl(descriptor, IOSSIOSPEED, &speed) == 0 || errno == ENOTTY;
        }
#else
        optional<speed_t> speed_constant(uint32_t baud) noexcept
        {
            switch (baud)
            {
            case 115200:
                return B115200;
            case 230400:
                return B230400;
            case 460800:
                return B460800;
            case 921600:
                return B921600;
            default:
                return nullopt;
            }
        }

        bool set_speed(int descriptor, uint32_t baud) noexcept
        {
            const optional<speed_t> speed = speed_constant(baud);
            termios settings{};
            return speed && tcgetattr(descriptor, &settings) == 0 && cfsetspeed(&settings, *speed) == 0 && tcsetattr(descriptor, TCSANOW, &settings) == 0;
        }
#endif

        timeval to_timeval(chrono::nanoseconds duration) noexcept
        {
            const auto micros = max(chrono::duration_cast<chrono::microseconds>(duration), chrono::microseconds{0}).count();
            timeval value{};
            value.tv_sec = static_cast<decltype(value.tv_sec)>(micros / 1'000'000);
            value.tv_usec = static_cast<decltype(value.tv_usec)>(micros % 1'000'000);
            return value;
        }
    }

    optional<SerialPort> SerialPort::open(const string &device, uint32_t baud)
    {
        FileDescriptor descriptor{::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK)};
        if (!descriptor.valid() || !configure_raw(descriptor.get()) || !set_speed(descriptor.get(), baud))
        {
            return nullopt;
        }
        tcflush(descriptor.get(), TCIOFLUSH);
        return SerialPort{std::move(descriptor)};
    }

    optional<SerialPort> SerialPort::adopt(FileDescriptor descriptor)
    {
        if (!descriptor.valid() || !make_non_blocking(descriptor))
        {
            return nullopt;
        }
        return SerialPort{std::move(descriptor)};
    }

    SerialPort::SerialPort(FileDescriptor descriptor) noexcept
        : descriptor_{std::move(descriptor)}
    {
    }

    bool SerialPort::wait_readable(chrono::nanoseconds timeout) const noexcept
    {
        fd_set readable;
        FD_ZERO(&readable);
        FD_SET(descriptor_.get(), &readable);
        timeval limit = to_timeval(timeout);
        return select(descriptor_.get() + 1, &readable, nullptr, nullptr, &limit) > 0;
    }

    span<const byte> SerialPort::read(span<byte> buffer) noexcept
    {
        const ssize_t received = ::read(descriptor_.get(), buffer.data(), buffer.size());
        if (received > 0)
        {
            return buffer.first(static_cast<size_t>(received));
        }
        if (received == 0 || !is_transient(errno))
        {
            connected_ = false;
        }
        return {};
    }

    bool SerialPort::write(span<const byte> bytes) noexcept
    {
        const ssize_t written = ::write(descriptor_.get(), bytes.data(), bytes.size());
        return written == static_cast<ssize_t>(bytes.size());
    }

}
