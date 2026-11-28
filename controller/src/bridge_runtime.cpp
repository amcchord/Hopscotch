#include "bridge_runtime.h"

#include "third_party.h"
#include <cstdarg>
#include <cstdio>

#include "ble_central.h"
#include "bridge_json.h"

namespace runtime {

bridge::BridgeCounters counters;
std::atomic<bool> stop_latched{false};
bridge::FrameQueue<bridge::NOTIFY_QUEUE_FRAMES> notifyQueue;
bridge::EventQueue<bridge::EVENT_QUEUE_DEPTH> eventQueue;
bridge::HostActivity hostActivity;

namespace {
portMUX_TYPE g_event_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE g_robot_mux = portMUX_INITIALIZER_UNLOCKED;
bridge::RobotView g_robot;
TaskHandle_t g_serial_task = nullptr;
}  // namespace

bool postEvent(const char* json, size_t len) {
    // The copy into the slot (<= 240 B) is the only work under the lock.
    portENTER_CRITICAL(&g_event_mux);
    const bool ok = eventQueue.push(json, len, notifyQueue.pushed());
    portEXIT_CRITICAL(&g_event_mux);
    if (!ok) counters.events_dropped.fetch_add(1, std::memory_order_relaxed);
    wakeSerial();
    return ok;
}

void postMessage(const char* evt, const char* fmt, ...) {
    char msg[160];
    va_list args;
    va_start(args, fmt);
    vsnprintf(msg, sizeof msg, fmt, args);
    va_end(args);
    char json[hoplink::MAX_BRIDGE_JSON + 1];
    const size_t n = bridge::buildMessageEvent(json, sizeof json, evt, msg);
    postEvent(json, n);
}

void postHello() {
    char json[hoplink::MAX_BRIDGE_JSON + 1];
    postEvent(json, bridge::buildHelloEvent(json, sizeof json));
}

void postStatus() {
    char json[hoplink::MAX_BRIDGE_JSON + 1];
    const bridge::LinkInfo link = ble_central::linkInfo();
    const bridge::CounterSnapshot c = bridge::snapshotCounters(counters);
    postEvent(json, bridge::buildStatusEvent(json, sizeof json, link, c, millis()));
}

void setRobotView(const bridge::RobotView& view) {
    portENTER_CRITICAL(&g_robot_mux);
    g_robot = view;
    portEXIT_CRITICAL(&g_robot_mux);
}

void clearRobotView() {
    portENTER_CRITICAL(&g_robot_mux);
    g_robot.valid = false;
    portEXIT_CRITICAL(&g_robot_mux);
}

bridge::RobotView robotView() {
    portENTER_CRITICAL(&g_robot_mux);
    const bridge::RobotView v = g_robot;
    portEXIT_CRITICAL(&g_robot_mux);
    return v;
}

void setSerialTask(void* task_handle) { g_serial_task = static_cast<TaskHandle_t>(task_handle); }

void wakeSerial() {
    TaskHandle_t t = g_serial_task;
    if (t) xTaskNotifyGive(t);
}

}  // namespace runtime
