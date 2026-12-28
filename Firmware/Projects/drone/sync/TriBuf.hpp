#pragma once

#include <atomic>
#include <cstdint>
#include <utility>

template <typename T> class TriBuf {
public:
    enum class Permutation : uint8_t { P123, P132, P213, P231, P312, P321 };

    class Writer {
        friend class TriBuf<T>;

    private:
        TriBuf *_buf;
        Writer(TriBuf &buf) : _buf(&buf) {}

    public:
        Writer() : _buf(nullptr) {}
        Writer(const Writer &) = delete;

        Writer(Writer &&that) {
            _buf = that._buf;
            that._buf = nullptr;
        }

        Writer& operator=(Writer that) {
            std::swap(this->_buf, that._buf);
            return *this;
        }

        ~Writer() {
            if (_buf)
                _buf->_has_writer.store(false, std::memory_order_release);
        }

        operator bool() const {
            return _buf != nullptr;
        }

        /// The element owned by the writer.
        /// After swap() this is a DIFFERENT element, with old contents: call
        /// data() again and write the whole value. publish() does both.
        T &data() {
            // exploits the fact that the reader will only swap the last two elements,
            // leaving the first intact
            auto perm = get_permutation(_buf->_state.load(std::memory_order_acquire));

            switch (perm) {
            case TriBuf::Permutation::P123:
            case TriBuf::Permutation::P132:
                return _buf->_data1;
            case TriBuf::Permutation::P213:
            case TriBuf::Permutation::P231:
                return _buf->_data2;
            case TriBuf::Permutation::P312:
            case TriBuf::Permutation::P321:
            default:
                return _buf->_data3;
            }
        }

        const T &data() const { return const_cast<Writer *>(this)->data(); }

        /// Copies a complete value and makes it available to the reader.
        void publish(const T &value) {
            data() = value;
            swap();
        }

        void swap() {
            uint8_t current = _buf->_state.load(std::memory_order_acquire);
            Permutation desired;

            // The permutation and the ready flag change together, so the reader
            // can never see one without the other
            do {
                switch (get_permutation(current)) {
                case Permutation::P123:
                    desired = Permutation::P213;
                    break;
                case Permutation::P132:
                    desired = Permutation::P312;
                    break;
                case Permutation::P213:
                    desired = Permutation::P123;
                    break;
                case Permutation::P231:
                    desired = Permutation::P321;
                    break;
                case Permutation::P312:
                    desired = Permutation::P132;
                    break;
                case Permutation::P321:
                default:
                    desired = Permutation::P231;
                    break;
                }
            } while (!_buf->_state.compare_exchange_weak(current, make_state(desired, true),
                std::memory_order_acq_rel,
                std::memory_order_acquire));
        }
    };

    class Reader {
        friend class TriBuf<T>;

    private:
        TriBuf *_buf;
        Reader(TriBuf &buf) : _buf(&buf) {}

    public:
        Reader() : _buf(nullptr) {}
        Reader(const Reader &) = delete;

        Reader(Reader &&that) {
            _buf = that._buf;
            that._buf = nullptr;
        }

        Reader& operator=(Reader that) {
            std::swap(this->_buf, that._buf);
            return *this;
        }

        ~Reader() {
            if (_buf)
                _buf->_has_reader.store(false, std::memory_order_release);
        }

        operator bool() const {
            return _buf != nullptr;
        }

        const T &data() {
            // exploits the fact that the writer will only swap the first two
            // elements, leaving the last intact
            auto perm = get_permutation(_buf->_state.load(std::memory_order_acquire));

            switch (perm) {
            case TriBuf::Permutation::P231:
            case TriBuf::Permutation::P321:
                return _buf->_data1;
            case TriBuf::Permutation::P132:
            case TriBuf::Permutation::P312:
                return _buf->_data2;
            case TriBuf::Permutation::P123:
            case TriBuf::Permutation::P213:
            default:
                return _buf->_data3;
            }
        }

        bool try_swap() {
            uint8_t current = _buf->_state.load(std::memory_order_acquire);
            Permutation desired;

            do {
                if (!is_middle_ready(current)) {
                    return false;
                }

                switch (get_permutation(current)) {
                case Permutation::P123:
                    desired = Permutation::P132;
                    break;
                case Permutation::P132:
                    desired = Permutation::P123;
                    break;
                case Permutation::P213:
                    desired = Permutation::P231;
                    break;
                case Permutation::P231:
                    desired = Permutation::P213;
                    break;
                case Permutation::P312:
                    desired = Permutation::P321;
                    break;
                case Permutation::P321:
                default:
                    desired = Permutation::P312;
                    break;
                }
            } while (!_buf->_state.compare_exchange_weak(current, make_state(desired, false),
                std::memory_order_acq_rel,
                std::memory_order_acquire));

            return true;
        }
    };

private:
    T _data1, _data2, _data3;

    // Current permutation, plus a flag set when the middle element holds data
    // that the reader has not taken yet
    static constexpr uint8_t MIDDLE_READY = 0x80;
    std::atomic<uint8_t> _state{make_state(Permutation::P123, false)};

    std::atomic<bool> _has_writer{false}, _has_reader{false};

    static constexpr uint8_t make_state(Permutation perm, bool middle_ready) {
        return static_cast<uint8_t>(perm) | (middle_ready ? MIDDLE_READY : 0);
    }

    static constexpr Permutation get_permutation(uint8_t state) {
        return static_cast<Permutation>(state & ~MIDDLE_READY);
    }

    static constexpr bool is_middle_ready(uint8_t state) {
        return (state & MIDDLE_READY) != 0;
    }

public:
    TriBuf() : _data1(), _data2(), _data3() {}

    TriBuf(const T &data) : _data1(data), _data2(data), _data3(data) {}

    TriBuf(const T &data_wr, const T &data_rd)
        : _data1(data_wr), _data2(), _data3(data_rd) {}

    Writer get_writer() {
        bool expected = false;
        // success:
        //   - acquire data written by previous writers and permutation
        // failure:
        //   - relaxed -> do nothing
        if (_has_writer.compare_exchange_strong(expected, true,
            std::memory_order_acquire,
            std::memory_order_relaxed
        )) {
            return Writer{*this};
        } else {
            return {};
        }
    }

    Reader get_reader() {
        bool expected = false;
        // success:
        //   - acquire data written by previous writers and permutation
        // failure:
        //   - relaxed -> do nothing
        if (_has_reader.compare_exchange_strong(expected, true,
            std::memory_order_acquire,
            std::memory_order_relaxed
        )) {
            return Reader{*this};
        } else {
            return {};
        }
    }
};
