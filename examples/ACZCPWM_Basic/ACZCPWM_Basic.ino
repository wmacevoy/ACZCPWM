//
// WARNING:
//
//  You are controlling 120V (or more) power.
//  Doing this wrong can kill you or others.
//  Get educated and get help before getting started.
//
// NO WARRANTY
//
//  We take NO RESPONSIBILITY for any actions regarding the
//  information and/or software provided here.
//
// WIRING (see the README for the full schematic and part values)
//
//  Zero-cross detector, H11AA1 optocoupler (isolates the Arduino from mains):
//
//    AC hot     --- R1 --- R2 --- H11AA1 pin 1
//    AC neutral ------------------ H11AA1 pin 2
//      R1, R2: 2 x 22kΩ 1/2W (120V)  or  2 x 47kΩ 1W (230V)
//
//    H11AA1 pin 5 (collector) --- Arduino Pin 2, and 47kΩ pull-up to +5V
//    H11AA1 pin 4 (emitter)   --- Arduino GND
//    H11AA1 pin 6 (base)      --- not connected
//
//  NEVER connect an Arduino pin to mains through resistors alone.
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
// The library switches whole AC cycles (no DC in the load).  The output
// pattern repeats every pwmPeriod * 2^pwmDither cycles (the "dither cycle";
// here 3 * 16 = 48 cycles = 0.8 s at 60 Hz).  Choose the two so that the
// dither cycle is a factor of the window you need accurate power over.
// Every dither cycle then receives the requested energy rounded to the
// nearest cycle: an error of at most 1 / (pwmPeriod * 2^(pwmDither+1)) of
// full power (getResolution()).  See "Dithering" in the README.
//
const uint16_t pwmPeriod = 3; // 1 <= pwmPeriod <= 65535
const uint16_t pwmDither = 4;   // 0 <= pwmDither <= 16

//
// You can drive multiple controllers, but they must all share the same zero-cross
// sense line (control SSR's using the same phase AC power).
//

#include <ACZCPWM.h>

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
  if (t < 0.0) {
    return 0.0;
  } else if (t < 60.0) { 
    // ramp from 0 to 1 in first minute  
    return t/60;
  } else if (t < 120.0) {
    // steady full on in second minute.
    return 1.0;
  } else if (t < 180.0) {
    // ramp from 1 to 0 in third minute
    return 1-(t-120.0)/60.0;
  } else {
    // off otherwise.
    return 0.0;
  }
}

void loop()
{
  double t=millis()/1000.0;
  double d=duty(t);
  pwm.setDuty(d);
}
