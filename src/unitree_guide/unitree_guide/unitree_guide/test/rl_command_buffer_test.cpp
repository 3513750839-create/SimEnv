#include <array>
#include <atomic>
#include <cassert>
#include <thread>

#include "FSM/CommandSnapshotBuffer.h"

namespace {

constexpr std::size_t kJointCount = 12;

bool isCompletePattern(const std::array<float, kJointCount>& value, float expected)
{
    for (float joint : value) {
        if (joint != expected) {
            return false;
        }
    }
    return true;
}

}  // namespace

int main()
{
    CommandSnapshotBuffer buffer;
    std::array<float, kJointCount> initial{};
    assert(!buffer.consume(initial));

    const std::array<float, kJointCount> zeros{};
    const std::array<float, kJointCount> ones = [] {
        std::array<float, kJointCount> value{};
        value.fill(1.0f);
        return value;
    }();

    std::atomic_bool writer_done(false);
    std::thread writer([&] {
        for (int i = 0; i < 20000; ++i) {
            buffer.publish((i % 2 == 0) ? zeros : ones);
        }
        writer_done.store(true, std::memory_order_release);
    });

    std::size_t observed = 0;
    while (!writer_done.load(std::memory_order_acquire) || observed == 0) {
        std::array<float, kJointCount> actual{};
        if (!buffer.consume(actual)) {
            std::this_thread::yield();
            continue;
        }
        assert(isCompletePattern(actual, 0.0f) || isCompletePattern(actual, 1.0f));
        ++observed;
    }

    writer.join();
    return observed > 0 ? 0 : 1;
}
