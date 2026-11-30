// A trimmed-down version of the kiln controller this library was written for.
// The full one, with a serial command interface for firing profiles and
// EEPROM settings, is https://github.com/wmacevoy/kiln

#include <PID_v1.h>
#include <PID_AutoTune_v0.h>
#include <Adafruit_MAX31855.h> // Adafruit MAX31855 library (Library Manager)
#include <SPI.h>
#include <ACZCPWM.h>

#define H(h) (double(h)*3600.0)
#define M(m) (double(m)*60.0)
#define S(s) (double(s))
#define HMS(h,m,s) (H(h)+M(m)+S(s))

#define K(k) (double(k))
#define C(c) (double(c)+273.16)
#define DEG_F(f) ((5.0/9.0)*double(f-32.0)+273.16)

// Edit this to change heating profile
// time (increasing) vs temperatures
const struct {
  double time;
  double temp;
} timeVsTemps [] = {
  { H(0.00),DEG_F( 100)},
  { H(0.25),DEG_F( 500)},
  { H(1.00),DEG_F(1000)},
  { H(1.20),DEG_F(1400)},
  { H(1.50),DEG_F(1400)},
  { H(2.10),DEG_F(920)},
  { H(3.00),DEG_F(920)},
  { H(3.20),DEG_F(100)}
};

const int nTimeVsTemps = sizeof(timeVsTemps)/sizeof(timeVsTemps[0]);

double temperatureProfile(double t)
{
  if (nTimeVsTemps < 2 ||
      t <= timeVsTemps[0].time ||
      t >= timeVsTemps[nTimeVsTemps-1].time) return 0;

  int i=1;
  while (i < nTimeVsTemps-1 && t >= timeVsTemps[i].time) {
    ++i;
  }

  double t0=timeVsTemps[i-1].time, t1=timeVsTemps[i].time;
  double k0=timeVsTemps[i-1].temp, k1=timeVsTemps[i].temp;

  double k=(k1)*(t-t0)/(t1-t0)+(k0)*(t1-t)/(t1-t0);
  return k;
}

const uint8_t zeroCrossDetectPin = 2;
// Arduino Pin 2 --- isolated zero-cross detector output (H11AA1 + 47kΩ pull-up).
// See the README Wiring section.  Never wire an Arduino pin to mains through resistors alone.


bool tuning = false;

const uint8_t heaterRelayPin = 13;
const uint8_t heaterGroundPin = 12;

// The PID changes the duty every second, so the heater uses sigma-delta
// mode: rounding error is carried from one setting to the next instead of
// being lost, and the total energy delivered stays within half a cycle of
// the total requested.  period and dither are then unused.  Remove the
// setSigmaDelta() call for dithered PWM with a 4 * 2^5 = 128 cycle window.
const uint8_t heaterPeriod = 4;
const uint8_t heaterDither = 5;

ACZCPWM heater;

void heaterSetup() {
  digitalWrite(heaterGroundPin,LOW);
  pinMode(heaterGroundPin,OUTPUT);
  heater.setup(zeroCrossDetectPin, heaterRelayPin, heaterPeriod, heaterDither);
  heater.setSigmaDelta();
  heater.setDuty(0);
}

// Same order as Adafruit breakout board
const uint8_t thermocoupleVccPin = 7;
const uint8_t thermocoupleGndPin = 8;
const uint8_t thermocoupleDOPin = 9;
const uint8_t thermocoupleCSPin = 10;
const uint8_t thermocoupleCLKPin = 11;

// K-type thermocouple amplifier (software SPI)
Adafruit_MAX31855 thermocouple(thermocoupleCLKPin,thermocoupleCSPin,thermocoupleDOPin);

void thermocoupleSetup() {
  digitalWrite(thermocoupleGndPin,LOW);
  digitalWrite(thermocoupleVccPin,HIGH);
  pinMode(thermocoupleGndPin,OUTPUT);
  pinMode(thermocoupleVccPin,OUTPUT);
  delay(500); // let the MAX31855 power up and finish a conversion
  thermocouple.begin();
}

// Temperature in Kelvin, or NAN on a thermocouple fault (open, shorted).
double readKelvin() {
  double c = thermocouple.readCelsius();
  return isnan(c) ? NAN : C(c);
}

// PID config
double Kp = 1.0;
double Ki = 2.5;
double Kd = 0.5;
double temperatureMeasured;
double powerOutput;
double temperatureGoal;

const uint8_t pidMode=AUTOMATIC;

PID pid(&temperatureMeasured,
        &powerOutput,
        &temperatureGoal,
        Kp,Ki,Kd, DIRECT);

// PID Auto tune library; this needs some tuning :o)

PID_ATune pidATune(&temperatureMeasured,&powerOutput);

void pidSetup()
{
  temperatureMeasured = readKelvin();
  temperatureGoal = temperatureMeasured;
  pid.SetMode(pidMode);
}

bool sensorFault = true; // until the first good reading

double t=0;
double pidTimeout=0;
double serialTimeout=0;

void setup()
{
  heaterSetup();
  thermocoupleSetup();
  pidSetup();
  Serial.begin(115200);
  Serial.print("setup.");
}


void serialLoop()
{
  if(Serial.available()) {
    char b = Serial.read();
    if (b == 'T') tuning=true;
    if (b == 't') tuning=false;
  }
  if (t >= serialTimeout) {
    serialTimeout += 5;
    Serial.print(" t=");
    Serial.print(t,1);
    Serial.print(" goal=");
    Serial.print(temperatureGoal,1);
    Serial.print(" measured=");
    Serial.print(temperatureMeasured,1);
    Serial.print(" rel_err=");
    Serial.print((temperatureMeasured-temperatureGoal)/temperatureGoal,6);
    Serial.print(" duty="); Serial.print(powerOutput/255.0,3);
    Serial.print(" temps="); Serial.print(nTimeVsTemps);
    Serial.println();
  }
}

void pidLoop()
{
  if (t >= pidTimeout) {
    pidTimeout += 1;

    temperatureGoal = temperatureProfile(t);
    temperatureMeasured = readKelvin();
    if (isnan(temperatureMeasured)) {
      // thermocouple fault: never heat blind
      sensorFault = true;
      tuning = false; // abort any auto-tune
      powerOutput = 0;
    } else {
      if (sensorFault) {
        // (re)start the PID from this reading, discarding any NaN state
        sensorFault = false;
        powerOutput = 0;
        pid.SetMode(MANUAL);
        pid.SetMode(pidMode);
      }
      pid.Compute();
    }
    if (temperatureGoal <= 0) {
      powerOutput = 0;
    }
  }
}

void heaterLoop() {
  // Final guard, after tuneLoop() which can overwrite powerOutput.
  if (sensorFault || temperatureGoal <= 0) {
    heater.setDuty(0);
  } else {
    heater.setDuty(powerOutput/255.0);
  }
}

void tuneLoop()
{
  static bool last = false;
  
  if (last == false && tuning == true) {
    pidATune.SetNoiseBand(0.5);
    pidATune.SetOutputStep(20);
    pidATune.SetLookbackSec(10);
    pidATune.SetControlType(1);
    Serial.println("started tune.");
  }

  if (last == true && tuning == false) {
    pidATune.Cancel();
    pid.SetMode(pidMode);
    Serial.println("stopped tune.");
  }

  if (tuning) {
    if (pidATune.Runtime() != 0) {
      tuning = false;

      Kp = pidATune.GetKp();
      Ki = pidATune.GetKi();
      Kd = pidATune.GetKd();
      Serial.print("Auto Tune");
      Serial.print(" Kp="); Serial.print(Kp,4);
      Serial.print(" Ki="); Serial.print(Ki,4);
      Serial.print(" Kd="); Serial.print(Kd,4);
      Serial.println();
      pid.SetMode(pidMode);
      pid.SetTunings(Kp,Ki,Kd);
    }
  }

  last = tuning;
}

void loop()
{
  t=millis()/1000.0;
  serialLoop();
  pidLoop();
  tuneLoop();
  heaterLoop();
}
