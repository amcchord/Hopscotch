#pragma once
// Host side of the bridge: USB-serial packet decoding/dispatch and the
// non-blocking outbound pump. Pure C++ (no Arduino); the firmware supplies a
// SerialPort backed by HardwareSerial and the native test a simulated one.
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "bridge_config.h"
#include "hoplink.h"
#include "spsc_ring.h"

namespace bridge {

// Byte stream to and from the host. None of these may block.
class SerialPort {
public:
    virtual size_t read(uint8_t* buf, size_t cap) = 0;          // bytes available now
    virtual size_t writable() = 0;                              // bytes writable without blocking
    virtual size_t write(const uint8_t* data, size_t len) = 0;

protected:
    ~SerialPort() = default;
};

class HostRxHandler {
public:
    virtual void onLinkFrame(const uint8_t* frame, size_t len) = 0;   // CHAN_LINK body
    virtual void onBridgeJson(const char* json, size_t len) = 0;      // CHAN_BRIDGE body, NUL-terminated

protected:
    ~HostRxHandler() = default;
};

// Decodes host->bridge packets and dispatches them. Packets that decode but
// carry an impossible frame length or an unknown channel are rejected and
// counted together with the decoder's COBS/CRC errors.
class HostRx {
public:
    size_t feed(const uint8_t* data, size_t n, HostRxHandler& handler) {
        size_t dispatched = 0;
        for (size_t i = 0; i < n; ++i) {
            if (!decoder_.feed(data[i])) continue;
            const uint8_t* body = decoder_.body();
            const size_t len = decoder_.length();
            if (decoder_.chan() == hoplink::CHAN_LINK && len >= hoplink::FRAME_HEADER && len <= hoplink::MAX_FRAME) {
                ++packets_;
                ++dispatched;
                handler.onLinkFrame(body, len);
            } else if (decoder_.chan() == hoplink::CHAN_BRIDGE && len > 0 && len <= hoplink::MAX_BRIDGE_JSON) {
                memcpy(json_, body, len);
                json_[len] = '\0';
                ++packets_;
                ++dispatched;
                handler.onBridgeJson(json_, len);
            } else {
                ++rejected_;
            }
        }
        return dispatched;
    }
    uint32_t errors() const { return decoder_.errors() + rejected_; }
    uint32_t packets() const { return packets_; }

private:
    hoplink::PacketDecoder decoder_;
    uint32_t rejected_ = 0, packets_ = 0;
    char json_[hoplink::MAX_BRIDGE_JSON + 1] = {};
};

// Upper bound of the wire size of a packet with a `len`-byte body.
constexpr size_t wireBound(size_t len) { return (len + 3) + (len + 3) / 254 + 2; }

// Encodes and writes one packet only if it fits in the port's free space
// right now; never blocks and never writes a partial packet.
class HostTx {
public:
    enum class Result : uint8_t { Sent, NoSpace, Invalid };

    Result send(SerialPort& port, uint8_t chan, const uint8_t* body, size_t len) {
        if (len > hoplink::MAX_FRAME) return Result::Invalid;
        if (port.writable() < wireBound(len) + SERIAL_TX_SLACK) return Result::NoSpace;
        const size_t n = hoplink::encodePacket(chan, body, len, wire_, sizeof wire_);
        if (!n) return Result::Invalid;
        port.write(wire_, n);
        ++packets_;
        bytes_ += n;
        return Result::Sent;
    }
    uint32_t packets() const { return packets_; }
    uint32_t bytes() const { return bytes_; }

private:
    uint8_t wire_[hoplink::MAX_PACKET_WIRE];
    uint32_t packets_ = 0, bytes_ = 0;
};

// Sees every robot frame as it is handed to the host (read-only; the bridge
// uses it for Status decoding).
class FrameObserver {
public:
    virtual void onFrameToHost(const uint8_t* frame, size_t len) = 0;

protected:
    ~FrameObserver() = default;
};

// Moves queued bridge events and robot frames to the host without blocking.
// An event goes out as soon as its barrier is met (all frames queued before
// it have been sent); frames fill the rest of the available space. Stops at
// the first packet that does not fit, leaving it queued for the next call:
// back-pressure ends at the (lock-free) queues, whose producers drop and
// count when full. Returns the number of packets written.
template <size_t NF, size_t NE>
size_t pumpOutbound(FrameQueue<NF>& frames, EventQueue<NE>& events, HostTx& tx, SerialPort& port,
                    FrameObserver* observer, size_t max_packets = 64) {
    size_t sent = 0;
    while (sent < max_packets) {
        const EventSlot* ev = events.front();
        if (ev && counterReached(frames.popped(), ev->after)) {
            const HostTx::Result r = tx.send(port, hoplink::CHAN_BRIDGE, reinterpret_cast<const uint8_t*>(ev->json), ev->len);
            if (r == HostTx::Result::NoSpace) break;
            events.pop();
            if (r == HostTx::Result::Sent) ++sent;
            continue;
        }
        const FrameSlot* f = frames.front();
        if (!f) break;
        const HostTx::Result r = tx.send(port, hoplink::CHAN_LINK, f->data, f->len);
        if (r == HostTx::Result::NoSpace) break;
        if (observer) observer->onFrameToHost(f->data, f->len);
        frames.pop();
        if (r == HostTx::Result::Sent) ++sent;
    }
    return sent;
}

}  // namespace bridge
