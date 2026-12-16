#pragma once

#include <array>
#include <atomic>
#include <cstdint>

template <typename T, uint32_t N>
class SpscQueue {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");

private:
    std::array<T, N> buf_{};
    std::atomic<uint32_t> head_{0}, tail_{0};

public:

    bool push(const T& v) {
        uint32_t h = head_.load(std::memory_order_relaxed);

        if (h - tail_.load(std::memory_order_acquire) == N)
            return false;

        buf_[h & (N - 1)] = v;
        head_.store(h + 1, std::memory_order_release);
        return true;
    }

    bool pop(T& out) {
        uint32_t t = tail_.load(std::memory_order_relaxed);

        if (head_.load(std::memory_order_acquire) == t)
            return false;

        out = buf_[t & (N - 1)];
        tail_.store(t + 1, std::memory_order_release);
        return true;
    }
};
