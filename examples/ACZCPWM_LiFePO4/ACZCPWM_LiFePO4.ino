//
// LiFePO4 cold-weather charge control from a 24 V AC heating circuit
//
// Charging a LiFePO4 cell below 0 °C plates lithium metal onto the anode,
// which is permanent damage.  This sketch keeps the pack warm with a heater
// that runs from the charging source, and only lets the charger run when
// the cells are warm enough:
//
//   * no 24 V AC:        heater off, charger off (the pack is never used
//                        to heat itself; discharging cold LiFePO4 is fine)
//   * below 2 °C:        charger off, ALL of the source goes to the heater
//   * back above 3.5 °C: charger on, and part of the source (at most
//                        HEATER_SHARE_CHARGING) holds the pack at 4 °C
//   * sensor fault:      heater off, charger off
//
// The 2 °C / 3.5 °C gap is hysteresis, so the charger does not chatter on
// and off around one temperature.
//
// WARNING
//
//  This sketch is NOT the battery's protection.  Use a BMS with its own
//  low-temperature charge cutoff, and put a thermal fuse or thermostat on
//  the heater.  NO WARRANTY: you use this at your own risk.
//
// THE SOURCE
//
//  The charging source is the 24 V AC solenoid line of a home heating
//  circuit: the zone valve or solenoid that heats a shed or a livestock
//  waterer.  It is live only while that zone calls for heat, i.e. while
//  the space is in use.  The rest of the time the space, and the pack, can
//  sit below freezing.  When the zone comes on, the sketch warms the pack
//  first and only then lets the charger run.  (A sprinkler valve line
//  works the same way.)
//
//  Budget: the heater and charger share the zone's 24 V AC with its valve.
//  Keep the total within the spare capacity of the heating transformer
//  (often 40 VA, which also runs the boiler or furnace controls) and within
//  the rating of whatever switches the line (the thermostat or zone-control
//  output, often about 1 A).  For more power, let the zone line drive an
//  isolation relay that switches a separate 24 V AC transformer for the
//  heater and charger, which is standard HVAC practice.
//
//  A "power-stealing" thermostat leaks a little current through the line
//  while it is off.  Check that the sketch reports source=off with the zone
//  off; if it does not, the leakage is enough to look like AC.
//
//  Warm-up takes a while.  In a simulation of a 4S 20 Ah pack (about
//  2.8 kJ/°C) in an insulated box (0.2 W/°C) starting at -20 °C, a 10 W pad
//  needed about 2.5 h to reach 3.5 °C and a 20 W pad about 1.2 h; at
//  -10 °C, 1.4 h and 0.7 h.  Short sessions may not charge at all, so size
//  the pad to the pack and to how long the zone typically runs.  The box
//  holds heat for hours, so sessions close together help.
//
//  ACZCPWM switches whole AC cycles by default.  That matters here: half-
//  cycle switching would put DC through the shared transformer and
//  saturate it.
//
// WIRING
//
//  Zero-cross detector (pin 2), H11AA1 optocoupler, isolated from the 24 V:
//    24 V AC --- 2.2kΩ ¼W --- 2.2kΩ ¼W --- H11AA1 pin 1
//    24 V AC common ----------------------- H11AA1 pin 2
//    H11AA1 pin 5 (collector) --- Arduino pin 2, and 47kΩ pull-up to +5V
//    H11AA1 pin 4 (emitter)   --- Arduino GND
//  The same signal tells the sketch whether the source is present
//  (ACZCPWM::acPresent()).
//
//  Heater (pin 9): a zero-cross AC SSR switching a heater pad rated for
//  24 V AC.  Check the SSR's minimum load voltage: many are rated from
//  24 V AC, some only from 48 V.  The SSR drops about 1-1.5 V, a few
//  percent of 24 V.
//
//  Charger enable (pin 8): HIGH lets the charger run.  Use the charger's
//  enable input, or a relay in its supply.  A typical charger here is a
//  bridge rectifier and capacitor (about 32 V DC from 24 V AC) feeding a
//  CC/CV LiFePO4 charger (14.4 V for a 12.8 V pack).
//
//  Thermistor (A0): 10kΩ NTC, mounted on a cell, away from the heater pad,
//  so it reads the cells rather than the pad.
//    +5V --- 10kΩ 0.1% --- A0 --- NTC --- GND
//  Check it in ice water (0 °C, right where accuracy matters) and set
//  CAL_OFFSET_C.  (A MAX31855 thermocouple is not suitable: its ±2 °C
//  accuracy uses up the whole margin.)
//
//  Power the Arduino from the battery (through a regulator), so it keeps
//  running and keeps the charger off while the 24 V AC is absent.  Its
//  draw (tens of mA) is small next to what each heating session puts back.
//

#include <ACZCPWM.h>
#include <math.h>

const uint8_t zeroCrossDetectPin = 2;
const uint8_t heaterPin = 9;
const uint8_t chargeEnablePin = 8;
const uint8_t thermistorPin = A0;

// Temperatures, °C
const float TARGET_C = 4.0;            // hold the pack here while charging
const float CHARGE_OFF_BELOW_C = 2.0;  // stop charging, heat at full power
const float CHARGE_ON_ABOVE_C = 3.5;   // resume charging
const float HEATER_CUTOFF_C = 15.0;    // never heat above this

// While charging, the heater gets at most this fraction of its power.
// Size the heater and insulation so this share covers the box's heat loss
// at your coldest ambient.  If it can't, the pack slowly cools while
// charging and the charger cycles off and on.  That is still safe, just
// slower charging.
const float HEATER_SHARE_CHARGING = 0.5;

// PI control toward TARGET_C while charging.  A battery box is slow (hours),
// so these are gentle.  Tune for your pack and insulation.
const float KP = 0.5;    // duty per °C of error
const float KI = 0.001;  // duty per °C of error, per second

// Thermistor: 10kΩ at 25 °C, beta from its datasheet (use the 0/25 or
// 25/50 value), with a 10kΩ reference resistor to +5V.
const float R_REF = 10000.0;
const float R_25 = 10000.0;
const float BETA = 3950.0;
const float CAL_OFFSET_C = 0.0;

ACZCPWM heater;
bool charging = false;
float integral = 0;
unsigned long lastUpdate = 0;

// Returns NAN if the thermistor is open, shorted or out of range.
float readCelsius() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 16; ++i) sum += analogRead(thermistorPin);
  float a = sum / 16.0;
  if (a < 8 || a > 1015) return NAN;  // shorted or open
  float r = R_REF * a / (1023.0 - a);
  float c = 1.0 / (1.0 / 298.15 + log(r / R_25) / BETA) - 273.15 + CAL_OFFSET_C;
  if (c < -40 || c > 80) return NAN;
  return c;
}

void setup() {
  digitalWrite(chargeEnablePin, LOW);
  pinMode(chargeEnablePin, OUTPUT);
  Serial.begin(9600);
  heater.setup(zeroCrossDetectPin, heaterPin);  // full AC cycles
  heater.setSigmaDelta();  // the duty changes every second
  heater.setDuty(0);
}

void loop() {
  if (millis() - lastUpdate < 1000) return;
  lastUpdate += 1000;

  float t = readCelsius();
  bool source = ACZCPWM::acPresent();
  float duty = 0;

  if (isnan(t) || !source) {
    charging = false;
    integral = 0;
  } else {
    if (t < CHARGE_OFF_BELOW_C) charging = false;
    else if (t >= CHARGE_ON_ABOVE_C) charging = true;

    if (!charging) {
      duty = 1.0;                         // all of the source to the heater
      integral = HEATER_SHARE_CHARGING;   // hand over smoothly when charging starts
    } else {
      float error = TARGET_C - t;
      integral += KI * error;
      if (integral < 0) integral = 0;
      if (integral > HEATER_SHARE_CHARGING) integral = HEATER_SHARE_CHARGING;
      duty = KP * error + integral;
      if (duty < 0) duty = 0;
      if (duty > HEATER_SHARE_CHARGING) duty = HEATER_SHARE_CHARGING;
    }
    if (t > HEATER_CUTOFF_C) duty = 0;
  }

  heater.setDuty(duty);
  digitalWrite(chargeEnablePin, charging ? HIGH : LOW);

  Serial.print(F("T="));
  if (isnan(t)) Serial.print(F("FAULT")); else Serial.print(t, 2);
  Serial.print(F(" C, source="));
  Serial.print(source ? F("on") : F("off"));
  Serial.print(F(", charging="));
  Serial.print(charging ? F("on") : F("off"));
  Serial.print(F(", heater="));
  Serial.println(duty, 3);
}
