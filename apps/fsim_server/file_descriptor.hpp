#pragma once

namespace fsim::server
{

    class FileDescriptor
    {
    public:
        FileDescriptor() noexcept = default;
        explicit FileDescriptor(int value) noexcept;

        FileDescriptor(const FileDescriptor &) = delete;
        FileDescriptor &operator=(const FileDescriptor &) = delete;
        FileDescriptor(FileDescriptor &&other) noexcept;
        FileDescriptor &operator=(FileDescriptor &&other) noexcept;
        ~FileDescriptor();

        int get() const noexcept
        {
            return value_;
        }

        bool valid() const noexcept
        {
            return value_ >= 0;
        }

    private:
        int value_{-1};
    };

    bool make_non_blocking(const FileDescriptor &descriptor) noexcept;

}
