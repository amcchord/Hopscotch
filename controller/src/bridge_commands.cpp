#include "bridge_commands.h"

#include "third_party.h"

#include <cstdint>
#include <cstring>

#include "ble_central.h"
#include "bridge_json.h"
#include "bridge_runtime.h"

namespace bridge_commands {
namespace {

// Bump allocator over a static buffer so command parsing never touches the
// heap. Reset before every parse; a command (<= 240 bytes of JSON) needs well
// under 1 KB. Each block carries its size so reallocate() can copy.
class ArenaAllocator final : public ArduinoJson::Allocator {
public:
    void reset() { used_ = 0; }

    void* allocate(size_t size) override {
        const size_t need = kHeader + align(size);
        if (used_ + need > sizeof buf_) return nullptr;
        uint8_t* block = buf_ + used_;
        memcpy(block, &size, sizeof size);
        used_ += need;
        return block + kHeader;
    }
    void deallocate(void*) override {}
    void* reallocate(void* ptr, size_t new_size) override {
        if (!ptr) return allocate(new_size);
        uint8_t* block = static_cast<uint8_t*>(ptr) - kHeader;
        size_t old_size;
        memcpy(&old_size, block, sizeof old_size);
        if (block + kHeader + align(old_size) == buf_ + used_) {   // last block: grow/shrink in place
            const size_t base = static_cast<size_t>(block - buf_);
            if (base + kHeader + align(new_size) > sizeof buf_) return nullptr;
            used_ = base + kHeader + align(new_size);
            memcpy(block, &new_size, sizeof new_size);
            return ptr;
        }
        void* fresh = allocate(new_size);
        if (fresh) memcpy(fresh, ptr, old_size < new_size ? old_size : new_size);
        return fresh;
    }

private:
    static constexpr size_t kHeader = 8;
    static size_t align(size_t n) { return (n + 7u) & ~size_t{7}; }
    alignas(8) uint8_t buf_[2048];
    size_t used_ = 0;
};

ArenaAllocator g_arena;

void forward(const ble_central::Request& r) {
    if (!ble_central::request(r)) runtime::postMessage("error", "bridge busy, command dropped");
}

void dispatch(const bridge::BridgeCommand& c) {
    using bridge::CmdKind;
    ble_central::Request r;
    switch (c.kind) {
        case CmdKind::Hello: runtime::postHello(); return;
        case CmdKind::Status: runtime::postStatus(); return;
        case CmdKind::Scan:
            r.kind = ble_central::RequestKind::Scan;
            r.seconds = c.seconds;
            forward(r);
            return;
        case CmdKind::Connect:
            r.kind = ble_central::RequestKind::Connect;
            r.has_addr = c.has_addr;
            r.addr = c.addr;
            forward(r);
            return;
        case CmdKind::Disconnect:
            r.kind = ble_central::RequestKind::Disconnect;
            forward(r);
            return;
        case CmdKind::Auto:
            r.kind = ble_central::RequestKind::Auto;
            r.enabled = c.enabled;
            forward(r);
            return;
        case CmdKind::Invalid:
            break;
    }
    runtime::postMessage("error", "%s", c.error ? c.error : "invalid command");
}

}  // namespace

void handle(const char* json, size_t len) {
    g_arena.reset();
    JsonDocument doc(&g_arena);
    const DeserializationError err = deserializeJson(doc, json, len, DeserializationOption::NestingLimit(4));
    if (err) {
        runtime::postMessage("error", "bad json: %s", err.c_str());
        return;
    }
    JsonObjectConst obj = doc.as<JsonObjectConst>();
    if (obj.isNull()) {
        runtime::postMessage("error", "%s", "command must be a JSON object");
        return;
    }
    bridge::CommandFields f;
    JsonVariantConst cmd = obj["cmd"];
    if (cmd.is<const char*>()) f.cmd = cmd.as<const char*>();
    JsonVariantConst seconds = obj["seconds"];
    if (!seconds.isNull()) {
        f.has_seconds = true;
        f.seconds_is_number = seconds.is<double>();
        f.seconds = seconds.as<double>();
    }
    JsonVariantConst addr = obj["addr"];
    if (!addr.isNull()) {
        f.has_addr = true;
        f.addr = addr.is<const char*>() ? addr.as<const char*>() : nullptr;
    }
    JsonVariantConst enabled = obj["enabled"];
    if (!enabled.isNull()) {
        f.has_enabled = true;
        f.enabled_is_bool = enabled.is<bool>();
        f.enabled = enabled.as<bool>();
    }
    dispatch(bridge::interpretCommand(f));
}

}  // namespace bridge_commands
