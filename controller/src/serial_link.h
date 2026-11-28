#pragma once
// USB serial link to the host (CP2104/CH9102 UART bridge on UART0).
//
// One "serial" task (core 1) owns Serial: it decodes host packets, forwards
// link frames to the robot, handles bridge commands, polls StatusReq for the
// display when nobody else asks for status, and drains robot frames and
// bridge events to the host without ever blocking on the UART.
namespace serial_link {

void begin();     // configure and open Serial (call before anything can log)
void start();     // start the serial task
bool polling();   // the bridge is currently polling StatusReq itself

}  // namespace serial_link
