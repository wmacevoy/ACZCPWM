//
// WARNING:
//
//  You are controlling 120V (or more) power.
//  Doing this wrong can kill you or others.
//  Get educated and get help before getting started.
//
// NO WARRANY
//
//  We take NO RESPONSIBILITY for any actions regarding the
//  information and/or software provided here.
//
// WIRING
// 
//  Arduino GND   --- 100kΩ --- AC neutral line (white US/blue UK).
//  Arduino Pin 2 --- 100kΩ --- AC hot/phase (black US/brown UK).
// 
//     The internal protection diodes should protect the ATmega from
//     this +/- 170V (!) signal.  (At least it did on our Arduino UNO).
//
//  Arduino GND    --- - side of SSR control.
//  Arduino Pin 13 --- + side of SSR control.
//
//  We used this zero-cross sensing solid state relay:
//
//    https://www.sparkfun.com/products/13015
//
//     

const int zeroCrossDetectPin = 2; // must support interrupt-on-change
const int ssrControlPin = 13; // any digital pin

//
// resolution is 1 : pwmPeriod*pow(2,pwmDither+1).  More dither will be percieved
// as flicker during operation, but creates more precise control.  For a fixed
// duty value (0 <= duty <= 1), the output signal will quasi-repeat every pwmPeriod
// zero-crossings of the input signal.  The amount of on time every cycle will
// adjust by +0 or 1 to flicker (dither) in a more precise level of power on each
// pwmPeriod on average.
//
const uint16_t pwmPeriod = 3; // 1 <= pwmPeriod <= 65535
const uint16_t pwmDither = 4;   // 0 <= pwmDither <= 16

//
// You can drive multiple controllers, but they must all share the same zero-cross
// sense line (control SSR's using the same phase AC power).
//

#include <ACZCPWM.h>
#include <TimerOne.h> // required dependency

ACZCPWM pwm;

void setup()
{
  pwm.setup(zeroCrossDetectPin,ssrControlPin,pwmPeriod,pwmDither);
}

//
// time dependent duty profile just to illustrate
// three minutes: 0-1, 1-1, then 1-0
//

double duty(double t) {
  if (t < 0) {
    return 0;
  } else if (t < 60) { 
    // ramp from 0 to 1 in first minute  
    return t/60;
  } else if (t < 120) {
    // steady full on in second minute.
    return 1;
  } else if (t < 180) {
    // ramp from 1 to 0 in third minute
    return 1-(t-120)/60;
  } else {
    // off otherwise.
    return 0;
  }
}

void loop()
{
  double t=millis()/1000;
  double d=duty(t);
  pwm.setDuty(d);
}
