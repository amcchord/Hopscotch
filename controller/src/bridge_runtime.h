#pragma once
// Objects shared between the firmware's tasks:
//   NimBLE host task  -> notifyQueue (robot frames), counters
//   BLE manager task  -> events (connected/disconnected/scan/log)
//   serial task       -> drains notifyQueue + events to USB, decodes Status
//   Arduino loop (UI) -> STOP events, reads snapshots
// The queues are lock-free SPSC rings; event producers are serialised by a
// spinlock inside postEvent().
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "bridge_config.h"
#include "bridge_logic.h"
#include "spsc_ring.h"
#include "status_view.h"

namespace runtime {

extern bridge::BridgeCounters counters;
// Set by the local STOP control; while set, host RcTake requests are dropped so
// an agent cannot immediately retake control. Only a person can clear it
// (button B on the Core2). Disarm and all other frames still pass.
extern std::atomic<bool> stop_latched;
extern bridge::FrameQueue<bridge::NOTIFY_QUEUE_FRAMES> notifyQueue;   // producer: NimBLE host task only
extern bridge::EventQueue<bridge::EVENT_QUEUE_DEPTH> eventQueue;      // producers: postEvent(); consumer: serial task
extern bridge::HostActivity hostActivity;

// Queues one bridge JSON event (any task, never blocks). It is ordered after
// every robot frame already queued. Returns false (counted) when full.
bool postEvent(const char* json, size_t len);
// {"evt":<evt>,"msg":<printf text>}
void postMessage(const char* evt, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
void postHello();
void postStatus();

// Latest decoded robot Status (written by the serial task, read by the UI).
void setRobotView(const bridge::RobotView& view);
void clearRobotView();
bridge::RobotView robotView();

// Wakes the serial task (new frame or event queued). Safe from any task.
void wakeSerial();
void setSerialTask(void* task_handle);

}  // namespace runtime
