#include "ui.h"

#include "third_party.h"

#include <cstring>

#include "ble_central.h"
#include "bridge_config.h"
#include "bridge_json.h"
#include "bridge_runtime.h"
#include "hoplink.h"
#include "serial_link.h"
#include "status_view.h"

namespace ui {
namespace {

using bridge::Tone;
using bridge::UiLine;

constexpr int LINE_H = 16;                 // AsciiFont8x16
constexpr int STOP_Y = 176;                // below the 11 text rows
constexpr int STOP_H = 240 - STOP_Y;
constexpr uint16_t COLOR_BG = TFT_BLACK;
constexpr uint16_t COLOR_STOP = TFT_RED;
constexpr uint16_t COLOR_STOP_SENT = 0x7800;   // dark red
constexpr uint16_t COLOR_STOP_WARN = TFT_ORANGE;

enum class StopShow : uint8_t { Ready, Sent, Retrying, NotConnected, Failed };

UiLine g_drawn[bridge::UI_LINES];
bool g_drawn_valid[bridge::UI_LINES] = {};
bool g_details = false;
bridge::RateMeter g_tx_rate, g_rx_rate;
uint32_t g_last_draw = 0;

StopShow g_stop_show = StopShow::Ready;
uint32_t g_stop_show_until = 0;
bool g_stop_pending = false;               // Disarm write failed; retrying
uint32_t g_stop_retry_until = 0;
uint32_t g_vibration_off = 0;

uint16_t toneColor(Tone t) {
    switch (t) {
        case Tone::Title: return TFT_CYAN;
        case Tone::Good: return TFT_GREEN;
        case Tone::Warn: return TFT_YELLOW;
        case Tone::Bad: return TFT_RED;
        case Tone::Dim: return TFT_DARKGREY;
        default: return TFT_WHITE;
    }
}

void drawLine(size_t row, const UiLine& line) {
    // Pad to the full width so the opaque glyph cells overwrite old text:
    // no clearing, no flicker.
    char padded[bridge::UI_COLS + 1];
    snprintf(padded, sizeof padded, "%-40.40s", line.text);
    M5.Display.setTextColor(toneColor(line.tone), COLOR_BG);
    M5.Display.drawString(padded, 0, static_cast<int32_t>(row) * LINE_H);
}

void drawStop() {
    auto& d = M5.Display;
    uint16_t color = COLOR_STOP;
    const bool latched = runtime::stop_latched.load();
    const char* text = latched ? "STOP  (latched: B)" : "STOP";
    switch (g_stop_show) {
        case StopShow::Sent: color = COLOR_STOP_SENT; text = "DISARM SENT"; break;
        case StopShow::Retrying: color = COLOR_STOP_WARN; text = "RETRYING..."; break;
        case StopShow::NotConnected: color = COLOR_STOP_WARN; text = "NOT CONNECTED"; break;
        case StopShow::Failed: color = COLOR_STOP_WARN; text = "DISARM FAILED"; break;
        default: break;
    }
    d.startWrite();
    d.fillRect(0, STOP_Y, 320, STOP_H, COLOR_BG);
    d.fillRoundRect(4, STOP_Y + 3, 312, STOP_H - 6, 10, color);
    d.setTextColor(TFT_WHITE);
    d.setTextDatum(textdatum_t::middle_center);
    d.setFont(g_stop_show == StopShow::Ready && !latched ? &fonts::FreeSansBold18pt7b : &fonts::FreeSansBold12pt7b);
    d.drawString(text, 160, STOP_Y + STOP_H / 2);
    d.setTextDatum(textdatum_t::top_left);
    d.setFont(&fonts::AsciiFont8x16);
    d.endWrite();
}

void showStop(StopShow s, uint32_t now) {
    g_stop_show = s;
    g_stop_show_until = now + bridge::STOP_FEEDBACK_MS;
    drawStop();
}

bool sendDisarm() {
    uint8_t frame[hoplink::FRAME_HEADER];
    const size_t n = hoplink::buildFrame(frame, sizeof frame, hoplink::Type::Disarm, 0, nullptr, 0);
    if (ble_central::writeFrame(frame, n) != ble_central::WriteResult::Ok) return false;
    runtime::counters.to_robot.fetch_add(1, std::memory_order_relaxed);
    runtime::counters.own_frames.fetch_add(1, std::memory_order_relaxed);
    return true;
}

// Local safety stop: independent of the host. Disarm is sent first, the
// event and the feedback come after.
void onStop(uint32_t now) {
    runtime::stop_latched.store(true);   // before anything else: no retake while we report
    const bool linked = ble_central::connected();
    const bool sent = linked && sendDisarm();
    g_stop_pending = linked && !sent;
    g_stop_retry_until = now + bridge::STOP_RETRY_MS;
    char json[64];
    runtime::postEvent(json, bridge::buildStopEvent(json, sizeof json, sent));
    showStop(sent ? StopShow::Sent : (linked ? StopShow::Retrying : StopShow::NotConnected), now);
    M5.Power.setVibration(160);   // touch buttons give no tactile feedback
    g_vibration_off = now + 120;
}

void retryStop(uint32_t now) {
    if (!g_stop_pending) return;
    if (ble_central::connected() && sendDisarm()) {
        g_stop_pending = false;
        runtime::postMessage("log", "%s", "STOP: disarm sent after retry");
        showStop(StopShow::Sent, now);
    } else if (!ble_central::connected() || bridge::counterReached(now, g_stop_retry_until)) {
        g_stop_pending = false;
        runtime::postMessage("error", "%s", "STOP: disarm could not be sent");
        showStop(StopShow::Failed, now);
    }
}

bool stopTouched() {
    for (size_t i = 0, n = M5.Touch.getCount(); i < n; ++i) {
        const auto& t = M5.Touch.getDetail(i);
        if (t.wasPressed() && t.y >= STOP_Y && t.y < 240) return true;
    }
    return false;
}

void redraw(uint32_t now) {
    bridge::UiModel m;
    m.now_ms = now;
    m.link = ble_central::linkInfo();
    m.counters = bridge::snapshotCounters(runtime::counters);
    g_tx_rate.update(now, m.counters.to_robot);
    g_rx_rate.update(now, m.counters.from_robot);
    m.to_robot_rate = g_tx_rate.rate();
    m.from_robot_rate = g_rx_rate.rate();
    m.host_active = runtime::hostActivity.active(now);
    m.polling = serial_link::polling();
    m.robot = runtime::robotView();

    UiLine lines[bridge::UI_LINES];
    if (g_details) bridge::formatDetailsPage(m, lines);
    else bridge::formatMainPage(m, lines);

    M5.Display.startWrite();
    for (size_t i = 0; i < bridge::UI_LINES; ++i) {
        if (g_drawn_valid[i] && g_drawn[i].tone == lines[i].tone && !strcmp(g_drawn[i].text, lines[i].text)) continue;
        drawLine(i, lines[i]);
        g_drawn[i] = lines[i];
        g_drawn_valid[i] = true;
    }
    M5.Display.endWrite();
}

}  // namespace

void begin() {
    auto& d = M5.Display;
    d.setBrightness(160);
    d.fillScreen(COLOR_BG);
    d.setFont(&fonts::AsciiFont8x16);
    d.setTextSize(1);
    d.setTextDatum(textdatum_t::top_left);
    d.setTextWrap(false);
    drawStop();
}

void tick() {
    M5.update();
    const uint32_t now = millis();

    // STOP first: nothing below may delay it.
    if (M5.BtnA.wasPressed() || stopTouched()) onStop(now);
    retryStop(now);

    if (M5.BtnB.wasClicked()) {
        if (runtime::stop_latched.exchange(false)) {
            // A person acknowledged the stop; agents may take control again.
            runtime::postMessage("log", "%s", "STOP latch cleared on the Core2");
            drawStop();
        } else {
            ble_central::Request r;
            r.kind = ble_central::RequestKind::Reconnect;
            ble_central::request(r);
        }
    }
    if (M5.BtnC.wasClicked()) {
        g_details = !g_details;
        for (bool& v : g_drawn_valid) v = false;
        g_last_draw = now - bridge::UI_REFRESH_MS;   // redraw now
    }

    if (g_vibration_off && bridge::counterReached(now, g_vibration_off)) {
        M5.Power.setVibration(0);
        g_vibration_off = 0;
    }
    if (g_stop_show != StopShow::Ready && !g_stop_pending && bridge::counterReached(now, g_stop_show_until)) {
        g_stop_show = StopShow::Ready;
        drawStop();
    }
    if (bridge::elapsed(now, g_last_draw) >= bridge::UI_REFRESH_MS) {
        g_last_draw = now;
        redraw(now);
    }
}

}  // namespace ui
