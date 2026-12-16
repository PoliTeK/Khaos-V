#pragma once

#include <array>
#include <atomic>
#include <cstdint>

template <typename T, uint32_t N>
class CaptureBuffer {
    enum class State : uint8_t { Capturing, Ready };

private:
    std::array<T, N> buf_{};
    uint32_t idx_ = 0; // ISR-only
    std::atomic<State> state_{State::Capturing};

public:
    // ISR side: call once per decimated sample
    void write(const T& v) {
        if (state_.load(std::memory_order_acquire) != State::Capturing)
            return;

        buf_[idx_++] = v;

        if (idx_ == N) {
            idx_ = 0;
            state_.store(State::Ready, std::memory_order_release);
        }
    }

    // main side
    [[nodiscard]] bool ready() const {
        return state_.load(std::memory_order_acquire) == State::Ready;
    }

    // valid only while ready()
    const T* data() const {
        return buf_.data();
    }

    void rearm() { state_.store(State::Capturing, std::memory_order_release); }
};

