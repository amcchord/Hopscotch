#pragma once
// Fixed-capacity single-producer / single-consumer ring of fixed-size slots.
// Pure C++17, no allocation. The producer and consumer may run on different
// cores: indices are free-running 32-bit counters published with
// acquire/release ordering, so neither side ever takes a lock or blocks.
//
// Several producers may share one ring only if they serialise their
// reserve()/commit() pairs themselves (the firmware does this for bridge
// events with a spinlock).
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "hoplink.h"

namespace bridge {

template <typename Slot, size_t N>
class SpscRing {
    static_assert(N > 0 && (N & (N - 1)) == 0, "capacity must be a power of two");

public:
    // --- producer side -------------------------------------------------------
    // Returns a slot to fill, or nullptr (and counts a drop) when full. The
    // slot becomes visible to the consumer only after commit().
    Slot* reserve() {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        if (head - tail_.load(std::memory_order_acquire) >= N) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return nullptr;
        }
        return &slots_[head & (N - 1)];
    }
    void commit() { head_.store(head_.load(std::memory_order_relaxed) + 1, std::memory_order_release); }

    // --- consumer side -------------------------------------------------------
    const Slot* front() const {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        if (head_.load(std::memory_order_acquire) == tail) return nullptr;
        return &slots_[tail & (N - 1)];
    }
    void pop() { tail_.store(tail_.load(std::memory_order_relaxed) + 1, std::memory_order_release); }
    // Discards everything currently queued (consumer only).
    void clear() { tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release); }

    // --- either side (approximate while the other side is active) ------------
    size_t size() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
    bool empty() const { return size() == 0; }
    static constexpr size_t capacity() { return N; }
    uint32_t pushed() const { return head_.load(std::memory_order_acquire); }  // total committed
    uint32_t popped() const { return tail_.load(std::memory_order_acquire); }  // total consumed
    uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

private:
    Slot slots_[N];
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    std::atomic<uint32_t> dropped_{0};
};

// One BLE link frame ([type][seq][payload]).
struct FrameSlot {
    uint16_t len;
    uint8_t data[hoplink::MAX_FRAME];
};

template <size_t N>
class FrameQueue : public SpscRing<FrameSlot, N> {
public:
    // Copies a frame in; false if it is too long or the queue is full.
    bool push(const uint8_t* frame, size_t len) {
        if (len > hoplink::MAX_FRAME) return false;
        FrameSlot* slot = this->reserve();
        if (!slot) return false;
        if (len) memcpy(slot->data, frame, len);
        slot->len = static_cast<uint16_t>(len);
        this->commit();
        return true;
    }
};

// One complete bridge JSON object for the host. `after` is an ordering
// barrier: the event is emitted only once the frame queue has consumed at
// least `after` frames, so (for example) a "disconnected" event never
// overtakes the last notifications received before the link dropped.
struct EventSlot {
    uint32_t after;
    uint16_t len;
    char json[hoplink::MAX_BRIDGE_JSON + 1];
};

template <size_t N>
class EventQueue : public SpscRing<EventSlot, N> {
public:
    bool push(const char* json, size_t len, uint32_t after) {
        if (len == 0 || len > hoplink::MAX_BRIDGE_JSON) return false;
        EventSlot* slot = this->reserve();
        if (!slot) return false;
        memcpy(slot->json, json, len);
        slot->json[len] = '\0';
        slot->len = static_cast<uint16_t>(len);
        slot->after = after;
        this->commit();
        return true;
    }
};

// Wrap-safe "a has reached b" for free-running 32-bit counters.
inline bool counterReached(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) >= 0; }

}  // namespace bridge
