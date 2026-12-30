// Mode dial (potentiometer) definitions shared by the robot program and the
// knob test (diag/knob_test.cpp), so the two can never disagree about which
// reading means which mode.
#pragma once

#include <Arduino.h>

#define PotentiometerPin 4    // ESP32-C6 GPIO4 / ADC1_CH4 (strapping pin)

// Readings are on the original Nano scale, 0-1023 across the knob's supply.
#define DIAL_ADC_BITS 10

// The knob is powered from 3.3V. The ESP32's raw ADC counts are not a straight
// line over 0-3.3V (3.27V reads only ~828 of 1023), so use the calibrated
// millivolt reading and scale that the way the Nano did: as a fraction of the
// knob's supply voltage.
#define DIAL_SUPPLY_MV 3300

// Set to 1 if the knob's 3.3V and GND wires are on the opposite outer pins to
// the original design, so STOP reads high and RC reads low. Saves re-soldering.
#define DIAL_REVERSED 1

// How many ADC samples readDial() averages, to smooth out single noisy reads.
#define DIAL_SAMPLES 8

static inline int readDial() {
  long mv = 0;
  for (int i = 0; i < DIAL_SAMPLES; i++) {
    mv += analogReadMilliVolts(PotentiometerPin);
  }
  mv /= DIAL_SAMPLES;
  long p = (mv * 1023L + DIAL_SUPPLY_MV / 2) / DIAL_SUPPLY_MV;
  if (p > 1023) p = 1023;
#if DIAL_REVERSED
  p = 1023 - p;
#endif
  return (int)p;
}

#define DIALMODE_STAND 0
#define DIALMODE_ADJUST 1
#define DIALMODE_TEST 2
#define DIALMODE_DEMO 3
#define DIALMODE_RC_GRIPARM 4
#define DIALMODE_RC 5

// Upper limit (exclusive) of each mode's reading range. Anything at or above
// the last limit is DIALMODE_RC.
// The original Nano values were 50 / 150 / 300 / 750 / 950. These are set
// roughly halfway between where this robot's dial positions measured
// (knob test, 2026-12-30): STOP 0-38, ADJUST 82, TEST 168, DEMO 381,
// RC+GRIP 832, RC 1023. Each position is then well clear of DIAL_HYSTERESIS.
#define DIAL_STAND_MAX   60
#define DIAL_ADJUST_MAX  125
#define DIAL_TEST_MAX    275
#define DIAL_DEMO_MAX    600
#define DIAL_GRIPARM_MAX 930

static inline int dialModeFromReading(int p) {
  if (p < DIAL_STAND_MAX)   return DIALMODE_STAND;
  if (p < DIAL_ADJUST_MAX)  return DIALMODE_ADJUST;
  if (p < DIAL_TEST_MAX)    return DIALMODE_TEST;
  if (p < DIAL_DEMO_MAX)    return DIALMODE_DEMO;
  if (p < DIAL_GRIPARM_MAX) return DIALMODE_RC_GRIPARM;
  return DIALMODE_RC;
}

// How far past a boundary the reading must go before the mode changes. Without
// this, a knob resting near a boundary flips between two modes many times a
// second, and the robot beeps on every flip.
#define DIAL_HYSTERESIS 15

static inline int dialModeLowerLimit(int mode) {
  switch (mode) {
    case DIALMODE_ADJUST:     return DIAL_STAND_MAX;
    case DIALMODE_TEST:       return DIAL_ADJUST_MAX;
    case DIALMODE_DEMO:       return DIAL_TEST_MAX;
    case DIALMODE_RC_GRIPARM: return DIAL_DEMO_MAX;
    case DIALMODE_RC:         return DIAL_GRIPARM_MAX;
    default:                  return 0;
  }
}

static inline int dialModeUpperLimit(int mode) {  // exclusive
  switch (mode) {
    case DIALMODE_STAND:      return DIAL_STAND_MAX;
    case DIALMODE_ADJUST:     return DIAL_ADJUST_MAX;
    case DIALMODE_TEST:       return DIAL_TEST_MAX;
    case DIALMODE_DEMO:       return DIAL_DEMO_MAX;
    case DIALMODE_RC_GRIPARM: return DIAL_GRIPARM_MAX;
    default:                  return 1024;
  }
}

// Like dialModeFromReading(), but stays in currentMode until the reading is
// clearly outside that mode's range. Pass -1 as currentMode if there is none yet.
static inline int dialModeWithHysteresis(int p, int currentMode) {
  if (currentMode >= DIALMODE_STAND && currentMode <= DIALMODE_RC &&
      p >= dialModeLowerLimit(currentMode) - DIAL_HYSTERESIS &&
      p < dialModeUpperLimit(currentMode) + DIAL_HYSTERESIS) {
    return currentMode;
  }
  return dialModeFromReading(p);
}

static inline const char *dialModeName(int mode) {
  switch (mode) {
    case DIALMODE_STAND:      return "STOP";
    case DIALMODE_ADJUST:     return "ADJUST";
    case DIALMODE_TEST:       return "TEST";
    case DIALMODE_DEMO:       return "DEMO";
    case DIALMODE_RC_GRIPARM: return "RC+GRIP";
    case DIALMODE_RC:         return "RC";
    default:                  return "?";
  }
}
