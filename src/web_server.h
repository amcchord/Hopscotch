#pragma once
#include <ESPAsyncWebServer.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <mbedtls/sha256.h>
#include <memory>
#include "network_snapshot.h"
#include "ota_progress.h"
#include "ota_metrics.h"

// Build with -DHOPSCOTCH_ENABLE_WIFI=0 for a Bluetooth-only robot: no Wi-Fi
// association, scans or recovery AP (and no association interlock at boot).
#ifndef HOPSCOTCH_ENABLE_WIFI
#define HOPSCOTCH_ENABLE_WIFI 1
#endif
// Build with -DHOPSCOTCH_ENABLE_BLE=0 for the previous Wi-Fi-only firmware
// (no Bluetooth link; Wi-Fi modem sleep stays off).
#ifndef HOPSCOTCH_ENABLE_BLE
#define HOPSCOTCH_ENABLE_BLE 1
#endif

class WebUI {
public:
    using ExportCallback = void(*)(Print*);
    using DisarmCallback = void(*)();
    using RawExportCallback = size_t(*)(uint8_t* dst, size_t capacity);
    void begin(ExportCallback export_log, DisarmCallback disarm, RawExportCallback export_raw = nullptr);
    // Control task: bounded value copy, no allocation, formatting, I/O or waits.
    void publish(const NetworkSnapshot& snapshot);
    MaintenanceGate maintenance;
    std::atomic<const char*> bootHealth{"unknown"};   // boot_health state name (static literal)
    bool connected() const { return _connected.load(); }
    void copyIp(char* out, size_t size);
    OtaProgress otaProgress() const;
private:
    AsyncWebServer _server{80};
    AsyncWebSocket _ws{"/ws"};
    QueueHandle_t _snapshots = nullptr;
    QueueHandle_t _otaProgress = nullptr;
    OtaProgress _ota_progress;
    OtaMetrics _ota_metrics;
    SemaphoreHandle_t _mutex = nullptr;
    ExportCallback _export = nullptr;
    RawExportCallback _export_raw = nullptr;
    DisarmCallback _disarm = nullptr;
    std::atomic<bool> _connected{false};
    String _json = "{}", _ip = "0.0.0.0";
    char _runningSlot[17] = "unknown", _imageSha[65] = {};
    uint32_t _otaCapacity = 0;
    int _networkCore = -1, _eventCore = -1;
    uint32_t _dropped = 0;
    bool _ap = false;
    uint32_t _reconnectAtMs = 0;
    AsyncWebServerRequest* _ota_request = nullptr;
    size_t _ota_size = 0, _ota_received = 0;
    uint32_t _ota_last_ms = 0, _restart_ms = 0;
    const char* _ota_failure = "";
    size_t _ota_failed_bytes = 0;
    uint32_t _ota_failed_idle_ms = 0;
    String _ota_sha;
    mbedtls_sha256_context _sha;
    std::weak_ptr<uint8_t> _download;
    void run();
    void setupRoutes();
    void refreshTelemetry();
    bool authorized(AsyncWebServerRequest* request);
    bool acquireMaintenance(bool ota = false);
    void releaseMaintenance();
    void publishOta(OtaPhase phase);
    void failOta(const char* reason);
    void upload(AsyncWebServerRequest* request, size_t index, uint8_t* data, size_t len, bool final);
};
