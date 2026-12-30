// Knob (mode dial) test for the Vorpal hexapod robot on the ESP32-C6.
//
// Upload with:   pio run -e knobtest -t upload -t monitor
//
// It never beeps and never moves a servo. Twice a second it prints:
//   - the dial reading (min / average / max of 64 samples) on the Nano's
//     0-1023 scale, worked out from the calibrated voltage like the robot does
//   - the voltage on the pin and the raw ADC count
//   - which mode the robot program would choose (with its hysteresis)
//   - how often the mode changed in the last half second. The robot beeps
//     on every change, so anything above 0 with the knob held still means
//     the reading is jittering across a mode boundary.
// Once a second it also checks the PCA9685 servo driver, because the robot
// program beeps (1200 Hz then 800 Hz) and resets the driver whenever it
// thinks the driver has gone to sleep.
//
// Turn the knob slowly through each position and note the readings.

#include <Arduino.h>
#include <Wire.h>
#include "DialMode.h"

#define ServoSDA 19
#define ServoSCL 20
#define SERVO_IIC_ADDR 0x40
#define SAMPLES 64
#define REPORT_MS 500

static int lastMode = -1;
static unsigned long modeChanges = 0;
static unsigned long lastReport = 0;
static unsigned long lastServoCheck = 0;

static void printBoundaries() {
  Serial.println("Mode ranges (10-bit reading):");
  Serial.printf("  STOP     0 - %d\n", DIAL_STAND_MAX - 1);
  Serial.printf("  ADJUST  %d - %d\n", DIAL_STAND_MAX, DIAL_ADJUST_MAX - 1);
  Serial.printf("  TEST    %d - %d\n", DIAL_ADJUST_MAX, DIAL_TEST_MAX - 1);
  Serial.printf("  DEMO    %d - %d\n", DIAL_TEST_MAX, DIAL_DEMO_MAX - 1);
  Serial.printf("  RC+GRIP %d - %d\n", DIAL_DEMO_MAX, DIAL_GRIPARM_MAX - 1);
  Serial.printf("  RC      %d - 1023\n", DIAL_GRIPARM_MAX);
  Serial.printf("Hysteresis: %d either side of each boundary. Reversed: %s\n",
                DIAL_HYSTERESIS, DIAL_REVERSED ? "yes" : "no");
  Serial.println();
}

static void checkServoDriver() {
  // The same check checkForServoSleep() does in the robot program.
  Wire.beginTransmission(SERVO_IIC_ADDR);
  Wire.write(0);
  int txResult = Wire.endTransmission();
  int got = Wire.requestFrom((uint8_t)SERVO_IIC_ADDR, (uint8_t)1);
  int mode1 = Wire.read();

  Serial.printf("  PCA9685: write=%d (0=ok) bytes=%d MODE1=", txResult, got);
  if (mode1 < 0) {
    Serial.print("none");
  } else {
    Serial.printf("0x%02X", mode1);
  }
  if (mode1 & 16) {
    Serial.println("  <-- robot would think the driver is ASLEEP: it would beep and reset it every 100 ms");
  } else {
    Serial.println("  ok");
  }
}

void setup() {
  Serial.begin(9600);
  delay(1500);  // give the serial monitor time to attach
  Serial.println();
  Serial.println("=== Vorpal knob test ===");

  analogReadResolution(DIAL_ADC_BITS);
  Wire.begin(ServoSDA, ServoSCL);
  Wire.setClock(100000);

  printBoundaries();

  // The PCA9685 powers up asleep (MODE1=0x11). The robot program wakes it in
  // setup(), so do the same here; otherwise the sleep check below would always
  // fire after a power cycle. All outputs power up fully off, so waking it does
  // not move any servo.
  Wire.beginTransmission(SERVO_IIC_ADDR);
  Wire.write(0);      // MODE1
  Wire.write(0x01);   // awake, ALLCALL on (the power-up default minus SLEEP)
  Wire.endTransmission();
  delay(1);
  Serial.println("  PCA9685 woken (it powers up asleep). If it reports ASLEEP again later,");
  Serial.println("  it lost power: that is the brown-out the robot beeps about.");
  checkServoDriver();
  Serial.println();
}

void loop() {
  int lo = 1023, hi = 0;
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    int p = readDial();
    lo = min(lo, p);
    hi = max(hi, p);
    sum += p;

    int mode = dialModeWithHysteresis(p, lastMode);  // exactly what the robot does
    if (lastMode != -1 && mode != lastMode) modeChanges++;
    lastMode = mode;
    delayMicroseconds(500);
  }
  int avg = sum / SAMPLES;

  if (millis() - lastReport >= REPORT_MS) {
    lastReport = millis();
    int mv = analogReadMilliVolts(PotentiometerPin);

    Serial.printf("knob avg=%4d min=%4d max=%4d (%4d mV, raw %4d)  mode=%-7s",
                  avg, lo, hi, mv, analogRead(PotentiometerPin), dialModeName(lastMode));
    if (dialModeFromReading(lo) != dialModeFromReading(hi)) {
      // The reading straddles a boundary; the hysteresis should stop this
      // turning into mode changes (see changes= below).
      Serial.printf("  near %s/%s boundary", dialModeName(dialModeFromReading(lo)),
                    dialModeName(dialModeFromReading(hi)));
    }
    if (modeChanges) {
      Serial.printf("  changes=%lu (robot would beep)", modeChanges);
    }
    Serial.println();
    modeChanges = 0;
  }

  if (millis() - lastServoCheck >= 1000) {
    lastServoCheck = millis();
    checkServoDriver();
  }
}
