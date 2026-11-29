#include "motor_manager.h"
#include <Arduino.h>
#include <cmath>

static MotorState makeMotor(uint8_t can_id, MotorRole role, bool reversed) {
    MotorState m = {};
    m.can_id = can_id;
    m.role = role;
    m.reversed = reversed;
    m.online = false;
    m.enabled = false;
    m.has_fault = false;
    m.position = 0;
    m.raw_position = 0;
    m.prev_raw_position = 0;
    m.unwrap_offset = 0;
    m._abs_pos_offset = 0;
    m.has_first_feedback = false;
    m.velocity = 0;
    m.torque = 0;
    m.temperature = 0;
    m.errors = 0;
    m.last_feedback_ms = 0;
    m.run_mode = RobstrideRunMode::CSP;
    return m;
}

void MotorManager::begin(Robstride* can_bus) {
    _can = can_bus;

    _motors[0] = makeMotor(DEFAULT_MOTOR_ID_FRONT_RIGHT, MotorRole::FrontRight, false);
    _motors[1] = makeMotor(DEFAULT_MOTOR_ID_BACK_RIGHT,  MotorRole::BackRight,  false);
    _motors[2] = makeMotor(DEFAULT_MOTOR_ID_BACK_LEFT,   MotorRole::BackLeft,   true);
    _motors[3] = makeMotor(DEFAULT_MOTOR_ID_FRONT_LEFT,  MotorRole::FrontLeft,  true);
    _motors[4] = makeMotor(DEFAULT_MOTOR_ID_ARM_LEFT,    MotorRole::ArmLeft,    false);
    _motors[5] = makeMotor(DEFAULT_MOTOR_ID_ARM_RIGHT,   MotorRole::ArmRight,   false);
    for (int i = 0; _can && i < NUM_MOTORS; ++i) _can->setRs05(_motors[i].can_id, i < NUM_DRIVE_MOTORS);

    _drive_armed = false;
    _arm_armed = false;
    _arming = {};
    _arming_just_completed = false;
    _arming_completed_drive = false;

    Serial.println("[Motors] Manager initialized with 6 motors");
}

void MotorManager::setMotorId(MotorRole role, uint8_t can_id) {
    int idx = static_cast<int>(role);
    if (idx < NUM_MOTORS) {
        _motors[idx].can_id = can_id;
        if (_can) _can->setRs05(can_id, idx < NUM_DRIVE_MOTORS);
    }
}

uint8_t MotorManager::getMotorId(MotorRole role) const {
    int idx = static_cast<int>(role);
    if (idx < NUM_MOTORS) {
        return _motors[idx].can_id;
    }
    return 0;
}

int MotorManager::findMotorByCanId(uint8_t can_id) {
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (_motors[i].can_id == can_id) return i;
    }
    return -1;
}

void MotorManager::configureMotorAfterEnable(int idx, float motor_pos) {
    MotorState& m = _motors[idx];
    m.enabled = true;
    m.run_mode = RobstrideRunMode::CSP;
    m.position = motor_pos;
    m.raw_position = 0.0f;
    m.prev_raw_position = 0.0f;
    m.unwrap_offset = 0.0f;
    m._abs_pos_offset = motor_pos;
    m.has_first_feedback = false;
    Serial.printf("[Motors] Enabled motor ID=%d in CSP mode (pos=%.3f)\n",
                  m.can_id, motor_pos);
}

// ---------------------------------------------------------------------------
// Non-blocking arming: request
// ---------------------------------------------------------------------------

void MotorManager::requestArmDrive() {
    if (!_can || isArming()) return;

    _arming_just_completed = false;
    _arming.step = ArmingStep::StopMotor;
    _arming.first_idx = 0;
    _arming.last_idx = NUM_DRIVE_MOTORS;
    _arming.current_idx = 0;
    _arming.step_start_ms = millis();
    _arming.all_ok = true;
    _arming.is_drive = true;
    _arming.pos_received = false;
    _arming.read_pos = 0.0f;

    Serial.println("[Motors] Arming drive motors (non-blocking)...");
}

void MotorManager::requestArmArms() {
    if (!_can || isArming()) return;

    _arming_just_completed = false;
    _arming.step = ArmingStep::StopMotor;
    _arming.first_idx = NUM_DRIVE_MOTORS;
    _arming.last_idx = NUM_MOTORS;
    _arming.current_idx = NUM_DRIVE_MOTORS;
    _arming.step_start_ms = millis();
    _arming.all_ok = true;
    _arming.is_drive = false;
    _arming.pos_received = false;
    _arming.read_pos = 0.0f;

    Serial.println("[Motors] Arming arm motors (non-blocking)...");
}

// ---------------------------------------------------------------------------
// Non-blocking arming: cancel (stops any already-enabled motors in this batch)
// ---------------------------------------------------------------------------

void MotorManager::cancelArming() {
    if (!isArming()) return;

    Serial.println("[Motors] Arming cancelled");

    for (int i = _arming.first_idx; i < _arming.current_idx; i++) {
        if (_motors[i].enabled) {
            _can->stopMotor(_motors[i].can_id, CAN_HOST_ID, false);
            _motors[i].enabled = false;
        }
    }

    _arming.step = ArmingStep::Idle;
}

// ---------------------------------------------------------------------------
// Non-blocking arming: advance one step per call
// ---------------------------------------------------------------------------

void MotorManager::updateArming() {
    if (!_can) return;

    _arming_just_completed = false;
    uint32_t now = millis();
    uint32_t elapsed = now - _arming.step_start_ms;
    int idx = _arming.current_idx;

    switch (_arming.step) {

    case ArmingStep::Idle:
    case ArmingStep::Complete:
    case ArmingStep::Failed:
        return;

    case ArmingStep::StopMotor: {
        MotorState& m = _motors[idx];
        _can->stopMotor(m.can_id, CAN_HOST_ID, true);
        _arming.step = ArmingStep::WaitStop;
        _arming.step_start_ms = now;
        break;
    }

    case ArmingStep::WaitStop:
        if (elapsed >= ARMING_STOP_DELAY_MS) {
            _arming.step = ArmingStep::SetMode;
            _arming.step_start_ms = now;
        }
        break;

    case ArmingStep::SetMode: {
        MotorState& m = _motors[idx];
        _can->setRunMode(m.can_id, CAN_HOST_ID, RobstrideRunMode::CSP);
        _arming.step = ArmingStep::WaitMode;
        _arming.step_start_ms = now;
        break;
    }

    case ArmingStep::WaitMode:
        if (elapsed >= ARMING_MODE_DELAY_MS) {
            _arming.step = ArmingStep::Enable;
            _arming.step_start_ms = now;
        }
        break;

    case ArmingStep::Enable: {
        MotorState& m = _motors[idx];
        bool ok = _can->enableMotor(m.can_id, CAN_HOST_ID);
        if (!ok) {
            Serial.printf("[Motors] Failed to enable motor ID=%d\n", m.can_id);
            _arming.all_ok = false;
            _arming.step = ArmingStep::NextMotor;
            _arming.step_start_ms = now;
        } else {
            _arming.step = ArmingStep::WaitEnable;
            _arming.step_start_ms = now;
        }
        break;
    }

    case ArmingStep::WaitEnable:
        if (elapsed >= ARMING_ENABLE_DELAY_MS) {
            _arming.step = ArmingStep::ReadPos;
            _arming.step_start_ms = now;
        }
        break;

    case ArmingStep::ReadPos: {
        MotorState& m = _motors[idx];
        _arming.pos_received = false;
        _arming.read_pos = 0.0f;
        _can->readParam(m.can_id, CAN_HOST_ID, RobstrideParam::MECH_POS);
        _arming.step = ArmingStep::WaitReadPos;
        _arming.step_start_ms = now;
        break;
    }

    case ArmingStep::WaitReadPos: {
        if (_arming.pos_received) {
            float motor_pos = _arming.read_pos;
            configureMotorAfterEnable(idx, motor_pos);

            _can->writeFloatParam(_motors[idx].can_id, CAN_HOST_ID,
                                  RobstrideParam::SPEED_LIMIT, 0.0f);
            _can->writeFloatParam(_motors[idx].can_id, CAN_HOST_ID,
                                  RobstrideParam::TARGET_POSITION, motor_pos);
            _can->writeU32Param(_motors[idx].can_id, CAN_HOST_ID,
                                RobstrideParam::CAN_TIMEOUT, MOTOR_CAN_TIMEOUT_VALUE);

            _arming.step = ArmingStep::WaitConfigure;
            _arming.step_start_ms = now;
        } else if (elapsed >= ARMING_READ_POS_TIMEOUT_MS) {
            Serial.printf("[Motors] WARNING: MECH_POS timeout for motor %d, assuming 0\n",
                          _motors[idx].can_id);
            configureMotorAfterEnable(idx, 0.0f);

            _can->writeFloatParam(_motors[idx].can_id, CAN_HOST_ID,
                                  RobstrideParam::SPEED_LIMIT, 0.0f);
            _can->writeFloatParam(_motors[idx].can_id, CAN_HOST_ID,
                                  RobstrideParam::TARGET_POSITION, 0.0f);
            _can->writeU32Param(_motors[idx].can_id, CAN_HOST_ID,
                                RobstrideParam::CAN_TIMEOUT, MOTOR_CAN_TIMEOUT_VALUE);

            _arming.step = ArmingStep::WaitConfigure;
            _arming.step_start_ms = now;
        }
        break;
    }

    case ArmingStep::WaitConfigure:
        if (elapsed >= ARMING_CONFIGURE_DELAY_MS) {
            _arming.step = ArmingStep::NextMotor;
            _arming.step_start_ms = now;
        }
        break;

    case ArmingStep::NextMotor: {
        _arming.current_idx++;
        if (_arming.current_idx >= _arming.last_idx) {
            if (_arming.is_drive) {
                _drive_armed = _arming.all_ok;
                Serial.printf("[Motors] Drive motors armed: %s\n",
                              _arming.all_ok ? "OK" : "PARTIAL");
            } else {
                _arm_armed = _arming.all_ok;
                Serial.printf("[Motors] Arm motors armed: %s\n",
                              _arming.all_ok ? "OK" : "PARTIAL");
            }
            _arming.step = ArmingStep::Complete;
            _arming_just_completed = true;
            _arming_completed_drive = _arming.is_drive;
        } else {
            if (elapsed >= ARMING_INTER_MOTOR_DELAY_MS) {
                _arming.step = ArmingStep::StopMotor;
                _arming.step_start_ms = now;
            }
        }
        break;
    }

    } // switch
}

// ---------------------------------------------------------------------------
// Disarm (always sends stop commands, regardless of armed state)
// ---------------------------------------------------------------------------

void MotorManager::disarmDriveMotors() {
    if (!_can) return;

    for (int i = 0; i < NUM_DRIVE_MOTORS; i++) {
        _can->stopMotor(_motors[i].can_id, CAN_HOST_ID, false);
        _motors[i].enabled = false;
    }
    _drive_armed = false;
    Serial.println("[Motors] Drive motors disarmed");
}

void MotorManager::disarmArmMotors() {
    if (!_can) return;

    for (int i = NUM_DRIVE_MOTORS; i < NUM_MOTORS; i++) {
        _can->stopMotor(_motors[i].can_id, CAN_HOST_ID, false);
        _motors[i].enabled = false;
    }
    _arm_armed = false;
    Serial.println("[Motors] Arm motors disarmed");
}

void MotorManager::disarmAll() {
    disarmDriveMotors();
    disarmArmMotors();
}

void MotorManager::enforceDriveStopped(uint32_t now) {
    if (!_can || _drive_armed || isArming()) return;
    if (now - _last_enforce_stop_ms < 250) return;

    for (int i = 0; i < NUM_DRIVE_MOTORS; i++) {
        MotorState& m = _motors[i];
        if (m.online && fabsf(m.velocity) > 0.5f) {
            _last_enforce_stop_ms = now;
            Serial.printf("[Motors] SAFETY: disarmed motor ID=%d still moving "
                          "(%.1f rad/s) -- re-sending stop\n", m.can_id, m.velocity);
            _can->stopMotor(m.can_id, CAN_HOST_ID, false);
            m.enabled = false;
        }
    }
}

bool MotorManager::sendDrivePosition(MotorRole role, float position_rad, float speed_limit_rad_s) {
    int idx = static_cast<int>(role);
    if (idx >= NUM_DRIVE_MOTORS || !_can || !_drive_armed) return false;

    MotorState& m = _motors[idx];
    float pos = m.reversed ? -position_rad : position_rad;
    float spd = fabsf(speed_limit_rad_s);

    return _can->sendPositionCommand(m.can_id, CAN_HOST_ID, pos, spd);
}

bool MotorManager::sendDriveSpeedLimit(MotorRole role, float speed_limit_rad_s) {
    int idx = static_cast<int>(role);
    if (idx >= NUM_DRIVE_MOTORS || !_can || !_drive_armed) return false;

    float spd = fabsf(speed_limit_rad_s);
    return _can->writeFloatParam(_motors[idx].can_id, CAN_HOST_ID,
                                 RobstrideParam::SPEED_LIMIT, spd);
}

// Check transmission and, for readable limits, retry until readback matches.
// CURRENT_LIMIT readback prevents the asymmetric torque observed under load.
// RS05 ACC_RAD is write-only (RS05 manual 260713, printed p52). A successful
// CAN enqueue is all we can check for that register, not motor-side acceptance.
bool MotorManager::writeFloatParamChecked(uint8_t can_id, uint16_t addr,
                                          float value, const char* name) {
    for (int attempt = 0; attempt < 4; attempt++) {
        const bool sent = _can->writeFloatParam(can_id, CAN_HOST_ID, addr, value);
        delay(2);
        if (!sent) {
            Serial.printf("[Motors] Param %s transmit failed for ID=%d (attempt %d)\n",
                          name, can_id, attempt + 1);
            continue;
        }
        if (addr == RobstrideParam::ACC_RAD) return true;

        float readback = 0.0f;
        const bool received = _can->readParamSync(can_id, CAN_HOST_ID, addr, readback, 30);
        if (received && fabsf(readback - value) < 0.01f) {
            return true;
        }
        if (!received) {
            Serial.printf("[Motors] Param %s readback missing for ID=%d (attempt %d)\n",
                          name, can_id, attempt + 1);
        } else {
            Serial.printf("[Motors] Param %s write to ID=%d not verified "
                          "(attempt %d, read %.2f, want %.2f)\n",
                          name, can_id, attempt + 1, readback, value);
        }
    }
    return false;
}

bool MotorManager::setDriveRunMode(MotorRole role, RobstrideRunMode mode,
                                   float acc_rad_s2, float current_limit_a) {
    int idx = static_cast<int>(role);
    if (idx >= NUM_DRIVE_MOTORS || !_can || !_drive_armed) return false;

    MotorState& m = _motors[idx];
    if (m.run_mode == mode && m.enabled) return true;

    // Stop -> write RUN_MODE -> re-enable (same sequence as arming)
    _can->stopMotor(m.can_id, CAN_HOST_ID, false);
    delay(20);
    _can->setRunMode(m.can_id, CAN_HOST_ID, mode);
    delay(5);
    bool ok = _can->enableMotor(m.can_id, CAN_HOST_ID);
    delay(10);
    if (!ok) {
        Serial.printf("[Motors] Run mode switch FAILED for ID=%d (enable)\n", m.can_id);
        m.enabled = false;
        return false;
    }

    if (mode == RobstrideRunMode::Speed) {
        // Manufacturer velocity-mode order: enable -> limit_cur -> acc_rad ->
        // spd_ref. The verified current-limit round trip also shows the motor
        // is answering parameter traffic before the write-only acceleration.
        // Telemetry (2026-11-28 survey) showed ID 30 intermittently capped near
        // the 20 rad/s^2 default when acceleration was written first, straight
        // after enable; reassertSpeedAcceleration() repeats it later.
        if (current_limit_a > 0.0f) {
            if (!writeFloatParamChecked(m.can_id, RobstrideParam::CURRENT_LIMIT,
                                         current_limit_a, "CURRENT_LIMIT")) {
                Serial.printf("[Motors] Current limit NOT confirmed on ID=%d\n", m.can_id);
                _can->stopMotor(m.can_id, CAN_HOST_ID, false);
                m.enabled = false;
                return false;
            }
        }
        // RS05 acceleration is write-only: only transmission can be checked.
        if (acc_rad_s2 > 0.0f) {
            if (!writeFloatParamChecked(m.can_id, RobstrideParam::ACC_RAD,
                                         acc_rad_s2, "ACC_RAD")) {
                _can->stopMotor(m.can_id, CAN_HOST_ID, false);
                m.enabled = false;
                return false;
            }
        }
        _can->writeFloatParam(m.can_id, CAN_HOST_ID,
                              RobstrideParam::TARGET_SPEED, 0.0f);
    } else if (mode == RobstrideRunMode::CSP) {
        // Hold the current position (speed limit 0 = motor default max is NOT
        // wanted here; 0 keeps it parked until the next real command)
        float pos = m.reversed ? -m.position : m.position;
        _can->writeFloatParam(m.can_id, CAN_HOST_ID,
                              RobstrideParam::SPEED_LIMIT, 0.0f);
        delayMicroseconds(200);
        _can->writeFloatParam(m.can_id, CAN_HOST_ID,
                              RobstrideParam::TARGET_POSITION, pos);
    }

    m.run_mode = mode;
    m.enabled = true;
    Serial.printf("[Motors] Motor ID=%d run mode -> %d\n",
                  m.can_id, static_cast<int>(mode));
    return true;
}

bool MotorManager::reassertSpeedAcceleration(MotorRole role, float acc_rad_s2) {
    int idx = static_cast<int>(role);
    if (idx >= NUM_DRIVE_MOTORS || !_can || !_drive_armed || !(acc_rad_s2 > 0.0f)) return false;
    const MotorState& m = _motors[idx];
    if (!m.enabled || m.run_mode != RobstrideRunMode::Speed) return false;
    return writeFloatParamChecked(m.can_id, RobstrideParam::ACC_RAD, acc_rad_s2, "ACC_RAD");
}

bool MotorManager::sendDriveSpeed(MotorRole role, float speed_rad_s) {
    int idx = static_cast<int>(role);
    if (idx >= NUM_DRIVE_MOTORS || !_can || !_drive_armed) return false;

    MotorState& m = _motors[idx];
    float spd = m.reversed ? -speed_rad_s : speed_rad_s;
    return _can->writeFloatParam(m.can_id, CAN_HOST_ID,
                                 RobstrideParam::TARGET_SPEED, spd);
}

bool MotorManager::sendArmPosition(MotorRole role, float position_rad, float speed_limit_rad_s) {
    int idx = static_cast<int>(role);
    if (idx < NUM_DRIVE_MOTORS || idx >= NUM_MOTORS || !_can || !_arm_armed) return false;

    MotorState& m = _motors[idx];
    return _can->sendPositionCommand(m.can_id, CAN_HOST_ID, position_rad, speed_limit_rad_s);
}

bool MotorManager::requestMotionFeedback(MotorRole role) {
    const int idx = static_cast<int>(role);
    return _can && idx >= 0 && idx < NUM_MOTORS
        && _can->sendMotionPing(_motors[idx].can_id);
}

void MotorManager::processFeedback() {
    if (!_can) return;

    RobstrideFeedback fb;
    // Called at 200 Hz. The old 16 x 50 Hz cap (800/s) could not keep up
    // with balance replies. Bound both message count and elapsed time.
    const uint32_t start = micros();
    for (int i = 0; i < 64 && uint32_t(micros() - start) < 1500; i++) {
        if (!_can->receiveFeedback(fb, 0)) break;
        if (!fb.valid) continue;

        // Handle param-read responses
        if (fb.is_param_response) {
            if (fb.param_addr == RobstrideParam::MECH_POS &&
                _arming.step == ArmingStep::WaitReadPos &&
                findMotorByCanId(fb.motor_id) == _arming.current_idx) {
                _arming.read_pos = fb.param_value;
                _arming.pos_received = true;
            } else if (fb.param_addr == RobstrideParam::VBUS &&
                       findMotorByCanId(fb.motor_id) >= 0 &&
                       std::isfinite(fb.param_value) && fb.param_value > 0.0f) {
                if (_bus_voltage == 0.0f && fb.param_value > 0.0f) {
                    Serial.printf("[Motors] First VBUS reading: %.1fV\n", fb.param_value);
                }
                _bus_voltage = fb.param_value;
                _voltage_ms = millis();
                _voltage_received = true;
            } else if (fb.param_addr == RobstrideParam::IQ_FILT) {
                int idx = findMotorByCanId(fb.motor_id);
                if (idx >= 0 && std::isfinite(fb.param_value)) {
                    _motor_current[idx] = fb.param_value;
                    _current_ms[idx] = millis();
                    _current_received |= 1u << idx;
                }
            }
            continue;
        }

        int idx = findMotorByCanId(fb.motor_id);
        if (idx < 0) continue;

        MotorState& m = _motors[idx];
        if (!fb.has_motion) {
            // A fault/ack is not a fresh motion sample. Preserve kinematics and
            // last_feedback_ms, and do not let a generic ack clear a fault.
            if (fb.has_fault) { m.has_fault = true; m.errors = fb.errors; }
            continue;
        }
        float sign = m.reversed ? -1.0f : 1.0f;

        // Unwrap position: the feedback encodes position in [-4pi, +4pi]
        // and wraps when the motor rotates beyond that range. We detect
        // wraps by looking for jumps larger than half the range and
        // accumulate an offset to produce a continuous position.
        float raw = fb.position;
        m.raw_position = raw;

        if (!m.has_first_feedback) {
            m.prev_raw_position = raw;
            // Compute initial unwrap offset so that:
            //   raw + unwrap_offset = abs_pos_offset (the motor's true position)
            // This aligns our coordinate system with the motor's internal counter.
            m.unwrap_offset = m._abs_pos_offset - raw;
            m.has_first_feedback = true;
        } else {
            float delta = raw - m.prev_raw_position;
            if (delta > POSITION_FEEDBACK_HALF) {
                m.unwrap_offset -= POSITION_FEEDBACK_RANGE;
            } else if (delta < -POSITION_FEEDBACK_HALF) {
                m.unwrap_offset += POSITION_FEEDBACK_RANGE;
            }
            m.prev_raw_position = raw;
        }

        m.position = (raw + m.unwrap_offset) * sign;
        m.velocity = fb.velocity * sign;
        m.torque = fb.torque * sign;
        m.temperature = fb.temperature;
        m.errors = fb.errors;
        m.has_fault = fb.has_fault;
        m.online = true;
        m.last_feedback_ms = millis();
    }
}

void MotorManager::checkTimeouts(uint32_t timeout_ms) {
    uint32_t now = millis();
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (_motors[i].online && (now - _motors[i].last_feedback_ms > timeout_ms)) {
            _motors[i].online = false;
        }
    }
}

void MotorManager::scanNextMotor() {
    if (!_can) return;

    // Scan cycle: 6 motion pings + 1 VBUS read + 1 IQ_FILT read = 8 slots
    static constexpr int SLOT_VBUS = NUM_MOTORS;
    static constexpr int SLOT_IQ   = NUM_MOTORS + 1;
    static constexpr int TOTAL_SLOTS = NUM_MOTORS + 2;

    if (_scan_index < NUM_MOTORS) {
        MotorState& m = _motors[_scan_index];
        _can->sendMotionPing(m.can_id);
    } else if (_scan_index == SLOT_VBUS) {
        for (int i = 0; i < NUM_MOTORS; i++) {
            if (_motors[i].online) {
                _can->readParam(_motors[i].can_id, CAN_HOST_ID, RobstrideParam::VBUS);
                break;
            }
        }
    } else if (_scan_index == SLOT_IQ) {
        // Read IQ_FILT from one motor per cycle, rotating through all motors
        for (int attempt = 0; attempt < NUM_MOTORS; attempt++) {
            int idx = (_iq_scan_index + attempt) % NUM_MOTORS;
            if (_motors[idx].online) {
                _can->readParam(_motors[idx].can_id, CAN_HOST_ID, RobstrideParam::IQ_FILT);
                _iq_scan_index = (idx + 1) % NUM_MOTORS;
                break;
            }
        }
    }

    _scan_index = (_scan_index + 1) % TOTAL_SLOTS;
}

float MotorManager::getTotalCurrent() const {
    float sum = 0.0f;
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (_motors[i].online) {
            float abs_current = _motor_current[i];
            if (abs_current < 0.0f) abs_current = -abs_current;
            sum += abs_current;
        }
    }
    return sum;
}

bool MotorManager::changeMotorCanIdOnBus(uint8_t old_id, uint8_t new_id) {
    if (!_can) return false;
    return _can->changeMotorCanId(old_id, CAN_HOST_ID, new_id);
}
