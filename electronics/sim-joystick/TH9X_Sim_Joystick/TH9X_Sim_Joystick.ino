// GreenTech: RC transmitter -> receiver -> ESP32-S3 -> USB joystick for RC flight sims
// Board: YD-ESP32-23 (ESP32-S3-N16R8). Plug the computer into the port marked "USB" (native USB), not "COM".
// Wiring that works (tested Nov 23 and Dec 1): receiver signal pins straight into GPIO 4, 5, 6, 7 (CH1-CH4), NO resistors.
// Receiver power: receiver + to the board's 3V3 pin (the 5V pin gets no power from USB on this board), receiver - to GND.
//
// Works with my FlySky TH9X + FS-R6B and with my dad's RadioLink + R8EF (R8EF must be in PWM mode = red LED;
// press its ID SET button twice quickly to switch). The RadioLink sends left-stick up/down on CH2, so in the sim:
// throttle = axis 2 (inverted), elevator = axis 3, aileron = axis 1, rudder = axis 4.

#include "USB.h"
#include "USBHIDGamepad.h"

USBHIDGamepad gamepad;

const int NCH = 4;
const int PINS[NCH] = {4, 5, 6, 7};          // CH1, CH2, CH3, CH4
volatile uint32_t riseUs[NCH];
volatile uint16_t widthUs[NCH] = {1488, 1488, 1066, 1488};
volatile uint32_t lastUs[NCH];

void IRAM_ATTR edge(int i) {
  uint32_t now = micros();
  if (digitalRead(PINS[i])) riseUs[i] = now;
  else {
    uint32_t w = now - riseUs[i];
    if (w > 800 && w < 2200) { widthUs[i] = w; lastUs[i] = now; }  // ignore noise
  }
}
void IRAM_ATTR e0() { edge(0); }
void IRAM_ATTR e1() { edge(1); }
void IRAM_ATTR e2() { edge(2); }
void IRAM_ATTR e3() { edge(3); }

// TH9X measured range 1066..1910 us (Nov 23)  ->  -127..127
int8_t toAxis(uint16_t us) {
  long v = map((long)us, 1070, 1905, -127, 127);
  if (v < -127) v = -127;
  if (v > 127) v = 127;
  return (int8_t)v;
}

void setup() {
  Serial.begin(115200);  // debug text on the "COM" port
  for (int i = 0; i < NCH; i++) pinMode(PINS[i], INPUT);
  attachInterrupt(PINS[0], e0, CHANGE);
  attachInterrupt(PINS[1], e1, CHANGE);
  attachInterrupt(PINS[2], e2, CHANGE);
  attachInterrupt(PINS[3], e3, CHANGE);
  gamepad.begin();
  USB.productName("GreenTech TH9X Sim");
  USB.begin();
}

void loop() {
  uint16_t w[NCH];
  bool alive[NCH];
  uint32_t now = micros();
  noInterrupts();
  for (int i = 0; i < NCH; i++) { w[i] = widthUs[i]; alive[i] = (now - lastUs[i]) < 100000; }
  interrupts();

  // left stick: X = rudder, Y = throttle   right stick: X = aileron, Y = elevator
  int8_t ail = toAxis(w[0]), ele = toAxis(w[1]), thr = toAxis(w[2]), rud = toAxis(w[3]);
  gamepad.send(-rud, -thr, ail, -ele, 0, 0, 0, 0);   // rudder flipped Nov 23 (was reversed in RC Plane 3)

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 250) {
    lastPrint = millis();
    Serial.printf("AIL %4u%s  ELE %4u%s  THR %4u%s  RUD %4u%s\n",
                  w[0], alive[0] ? "" : "(no signal)", w[1], alive[1] ? "" : "(no signal)",
                  w[2], alive[2] ? "" : "(no signal)", w[3], alive[3] ? "" : "(no signal)");
  }
  delay(5);
}
