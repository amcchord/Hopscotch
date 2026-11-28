#pragma once
// Core2 screen and controls (M5Unified), run from the Arduino loop task.
//   STOP area / button A : send Disarm to the robot immediately
//   button B             : reconnect (drop the link if up, reconnect now)
//   button C             : toggle main / details page
// Text lines are redrawn at 5 Hz, and only when their text changes.
namespace ui {

void begin();
void tick();   // call often (~100 Hz): reads touch/buttons, handles STOP, redraws

}  // namespace ui
