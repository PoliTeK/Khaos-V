#pragma once

#include <array>
#include <atomic>
#include <cstdint>

/// Circular buffer which allows to overwrite old values
/// N: ring size, must be a power of 2
template <typename T, uint32_t N>
class OverwriteRing {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");
private:
    std::array<T, N> buf_{};
    std::atomic<uint32_t> head_{0};

public:
    // ISR side: wait-free, no checks
    void push(const T& v) {
        uint32_t h = head_.load(std::memory_order_relaxed);
        buf_[h & (N - 1)] = v;
        head_.store(h + 1, std::memory_order_release);
    }

    // main side: copy the `count` most recent samples, oldest first.
    // Returns false if the ISR lapped the read on every attempt (not expected).
    bool snapshot(T* out, uint32_t count) const {
        for (int attempt = 0; attempt < 3; ++attempt) {
            uint32_t h1    = head_.load(std::memory_order_acquire);
            uint32_t start = h1 - count;      // unsigned wrap is fine; buffer starts zeroed

            for (uint32_t i = 0; i < count; ++i)
                out[i] = buf_[(start + i) & (N - 1)];

            std::atomic_thread_fence(std::memory_order_acquire);
            uint32_t h2 = head_.load(std::memory_order_acquire);

            if (h2 - start <= N) return true; // oldest copied slot was never overwritten
        }
        return false;
    }

    void snapshot_locked(T* out, uint32_t count) const {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        uint32_t start = head_ - count;

        for (uint32_t i = 0; i < count; ++i) {
            out[i] = buf_[(start + i) & (N - 1)];
        }

        __set_PRIMASK(primask);
    }
};
