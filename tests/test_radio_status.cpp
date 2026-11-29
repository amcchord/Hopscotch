#include "radio_status.h"
#include "crsf.h"
#include <cassert>
#include <fstream>
#include <iostream>
#include <limits>

static uint8_t crc(const std::vector<uint8_t>& f) {
    uint8_t result = 0;
    for (size_t i = 2; i < f.size() - 1; ++i) {
        result ^= f[i];
        for (int bit = 0; bit < 8; ++bit)
            result = (result & 128) ? (result << 1) ^ 0xD5 : result << 1;
    }
    return result;
}
static void fixture(std::ofstream& out, const char* name, const uint8_t* p, size_t n) {
    out << name << "={";
    for (size_t i=0; i<n; ++i) out << unsigned(p[i]) << ',';
    out << "},\n";
}
int main() {
    using namespace radio_status;
    assert(angle(-12.345f) == -1235 && angle(12.345f) == 1235);
    assert(angle(std::numeric_limits<float>::quiet_NaN()) == INT16_MIN);
    assert(angle(-1000) == -32767 && angle(1000) == 32767);
    assert(unsignedScaled(-3,10) == 0 && unsignedScaled(25.2f,10) == 252);
    assert(unsignedScaled(1e9f,10) == 65535);
    assert(unsignedScaled(std::numeric_limits<float>::infinity(),10) == 0);
    Snapshot s;
    s.sequence=0xABCD; s.flags=DriveArmed|RcLinked|ImuFresh|VoltageFresh|CurrentFresh;
    s.online=63; s.enabled=15; s.max_temp=43; s.tilt=-1235; s.error=75;
    s.voltage=252; s.motor_current=123; s.mode=1; s.label="WHEELS READY";
    uint8_t payload[STATUS_SIZE]; encode(s,payload);
    assert(payload[0]==0xEA && payload[1]==0xC8 && payload[2]=='H' && payload[3]=='S');
    assert(payload[6]==0xAB && payload[7]==0xCD && payload[10]==1);
    assert(payload[18]==0xFB && payload[19]==0x2D && payload[20]==0 && payload[21]==75);
    assert(payload[22]==0 && payload[23]==252 && payload[32]=='W' && payload[47]==0);
    // Pose/posture block: unknown arm angles and rate by default.
    assert(payload[48]==0x80 && payload[49]==0 && payload[50]==0x80 && payload[56]==0x80);
    assert(deci(-12.34f) == -123 && deci(std::numeric_limits<float>::quiet_NaN()) == INT16_MIN);
    CrsfReceiver rx; HardwareSerial uart;
    assert(!rx.sendRobotTelemetry(payload,sizeof(payload)));
    rx.begin(uart,1,2,420000);
    assert(rx.sendRobotTelemetry(payload,sizeof(payload)));
    assert(uart.tx.size()==64 && uart.tx[1]==62 && uart.tx[2]==0x7E);
    assert(uart.tx.back()==crc(uart.tx));
    uart.tx.clear(); uart.tx_space=63;
    assert(!rx.sendRobotTelemetry(payload,sizeof(payload)) && uart.tx.empty());
    assert(rx.telemetryDrops()==1);
    uart.tx_space=0;
    rx.sendFlightMode("BALANCE"); rx.sendBatteryTelemetry(25.2f,1); rx.sendAttitudeTelemetry(0,0,0);
    assert(uart.tx.empty() && rx.telemetryDrops()==4);
    uart.tx_space=128;
    assert(!rx.sendRobotTelemetry(nullptr,4) && !rx.sendRobotTelemetry(payload,61));
    std::ofstream fixtures("output/radio-fixtures.lua"); assert(fixtures);
    fixtures << "return {\n"; fixture(fixtures,"drive",payload,sizeof(payload));
    s.flags |= ArmsArmed; s.enabled=63; s.mode=2; s.phase=4; s.motion=256;
    s.tilt=8825; s.error=-45; s.label="BALANCING"; ++s.sequence;
    s.arm_left=deci(4.0f); s.arm_right=deci(-3.5f); s.posture=4; s.posture_flags=1|2|16|32;
    s.attempts=0x31; s.rate=deci(-2.5f); s.macro_last=(3<<4)|1; s.posture_reason=0;
    encode(s,payload);
    assert(payload[48]==0 && payload[49]==40 && payload[50]==0xFF && payload[51]==0xDD);
    assert(payload[52]==4 && payload[55]==0x31 && payload[56]==0xFF && payload[57]==0xE7 && payload[58]==0x31);
    fixture(fixtures,"balance",payload,sizeof(payload));
    Snapshot back = s;   // on its back, self-righting with the arm lever, wheels released
    back.flags = DriveArming|ArmsArmed|RcLinked|ImuFresh|VoltageFresh; back.enabled=48; back.mode=1; back.phase=0;
    back.motion=0; back.tilt=angle(-168.0f); back.error=INT16_MIN; back.label="SELF-RIGHTING";
    back.arm_left=deci(80.0f); back.arm_right=deci(81.0f); back.posture=7; back.posture_flags=1|2|8|16|64;
    back.attempts=0x30; back.rate=deci(9.0f); back.macro_last=0; ++back.sequence; encode(back,payload);
    fixture(fixtures,"selfright",payload,sizeof(payload));
    Snapshot gave = back;   // 3 failed hops: hands off until SD is cycled
    gave.flags = DriveArmed|ArmsArmed|RcLinked|ImuFresh|VoltageFresh; gave.enabled=63; gave.tilt=angle(2.0f);
    gave.label="3 TRIES FAILED"; gave.arm_left=deci(1.0f); gave.arm_right=deci(-2.0f); gave.posture=13;
    gave.posture_flags=1|2|16|32; gave.attempts=0x33; gave.posture_reason=4; gave.voltage=219; ++gave.sequence;
    encode(gave,payload);
    fixture(fixtures,"gaveup",payload,sizeof(payload));
    Snapshot legacy = s; ++legacy.sequence; encode(legacy,payload);   // a 48-byte robot (pre-posture)
    fixture(fixtures,"legacy",payload,STATUS_BASE_SIZE);
    s.faults=2; s.inner_fault=1024; ++s.sequence; encode(s,payload);
    fixture(fixtures,"fault",payload,sizeof(payload));
    uint8_t detail[DETAIL_SIZE]; encodeDetail(15,0x12345678,"tilt out of range (fallen)",detail);
    assert(detail[8]==0x12 && detail[11]==0x78 && detail[59]==0);
    fixture(fixtures,"detail",detail,sizeof(detail)); fixtures << "}\n";
    assert(rx.sendRobotTelemetry(detail,sizeof(detail)));
    assert(uart.tx.size()==64 && uart.tx.back()==crc(uart.tx));
    std::cout << "Radio encoding, full-frame TX backpressure, CRC and C++/Lua fixtures passed\n";
}
