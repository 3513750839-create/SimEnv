#ifndef COMMAND_SNAPSHOT_BUFFER_H
#define COMMAND_SNAPSHOT_BUFFER_H

#include <array>
#include <cstddef>
#include <mutex>

class CommandSnapshotBuffer
{
public:
    static constexpr std::size_t kJointCount = 12;
    using Snapshot = std::array<float, kJointCount>;

    void publish(const Snapshot& snapshot)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_ = snapshot;
        has_value_ = true;
    }

    bool consume(Snapshot& snapshot)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_value_) {
            return false;
        }
        snapshot = snapshot_;
        return true;
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        has_value_ = false;
    }

private:
    Snapshot snapshot_{};
    bool has_value_ = false;
    std::mutex mutex_;
};

#endif
