#pragma once

#include <M5Unified.h>
#include <M5GFX.h>
#include "motor_manager.h"
#include "crsf.h"
#include "arm_controller.h"
#include "ota_progress.h"

class Display {
public:
    void begin();
    void renderOta(const OtaProgress& progress, uint32_t now);
    // 0 = no Bluetooth session, 1 = Core2 bridge connected, 2 = agent in control.
    void setLinkState(uint8_t state) { _link_state = state; }

    // Render a full frame to the sprite then push to screen
    void render(const MotorManager& motors,
                const CrsfReceiver& crsf,
                bool wifi_connected,
                const char* ip_address,
                bool drive_armed,
                bool arm_armed,
                const ArmController* arm_ctrl = nullptr,
                bool drive_arming = false,
                bool arm_arming = false);

private:
    M5Canvas _sprite;
    bool _initialized = false;
    uint8_t _link_state = 0;

    void drawStatusBar(bool wifi_connected, const char* ip_address,
                       bool drive_armed, bool arm_armed,
                       bool drive_arming, bool arm_arming);
    void drawMotorDiagram(const MotorManager& motors);
    void drawChannelBars(const CrsfReceiver& crsf);
    void drawCalMode(const ArmController& arm_ctrl);

    // Color helpers
    uint16_t motorColor(const MotorState& m) const;
};
