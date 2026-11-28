#pragma once
// Framework and library headers. They are not clean under -Wextra
// (unused parameters in inline functions), so they are included here with
// that warning suspended; the bridge's own code keeps -Wall -Wextra -Werror.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#include <Arduino.h>
#include <ArduinoJson.h>
#include <M5Unified.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_log.h>
#pragma GCC diagnostic pop
