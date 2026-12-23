#include "file_descriptor.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <utility>

using namespace std;

namespace fsim::server
{

    FileDescriptor::FileDescriptor(int value) noexcept
        : value_{value}
    {
    }

    FileDescriptor::FileDescriptor(FileDescriptor &&other) noexcept
        : value_{exchange(other.value_, -1)}
    {
    }

    FileDescriptor &FileDescriptor::operator=(FileDescriptor &&other) noexcept
    {
        swap(value_, other.value_);
        return *this;
    }

    FileDescriptor::~FileDescriptor()
    {
        if (valid())
        {
            close(value_);
        }
    }

    bool make_non_blocking(const FileDescriptor &descriptor) noexcept
    {
        const int flags = fcntl(descriptor.get(), F_GETFL, 0);
        return flags >= 0 && fcntl(descriptor.get(), F_SETFL, flags | O_NONBLOCK) == 0;
    }

}
