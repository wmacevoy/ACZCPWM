# ACZCPWM
This library allows accurate control of one or more zero-cross solid state relays tied to the same phase AC power (50 or 60 Hz).  It relies on detecting the zero-cross and will <i>work poorly</i> with non zero-cross relays.

## Background

A zero-cross sensing solid state relay is useful for driving resistive and/or capacitive loads [1] [2].  There are three main styles of controlling a circuit driven by an AC power source

1. Random.  The device is switched on and off independent of the phase of the driving current.  This can lead to high in-rush currents and a noisy load.

2. Chop/Dimmer. The device is powered on a fixed time after the hot line crosses the zero, and then turned off when zero is crossed again.  This is how household dimmer switches behave.  The chop leads to high inrush currents and a noisy load.

3. Zero cross. The device is only switched on or off when the hot line voltage crosses the ground line (120 times per second on 60 Hz AC).

The device [3] is a typical low-cost ZC-SSR.  Driven by a dimmer (pot), it behaves like a chop/dimmer driver, but only the zero-cross mode is controllable via a microcontroller.

For accurate power applications, accounting for zero-cross can be difficult because of the following issues

* The number of cycles in AC (50/60 Hertz) is limited compared to DC PWM.  For example a simple analogWrite to the control line for a ZC SSR would be useless.

* In traditional PWM control (ignoring the zero cross), you are subject to a relatively large "aliasing" error.  For example, cycling 10 times per second at 60 Hz can create an 8% error in power depending on where the zero cross falls.

* To acheive finer control, a large interval is needed.  For example, to achieve about 1% accuracy, you would need a pulse width time of about 1 second for enough pulses.  For 0.1% accuracy you would need 8.3 second pulses.

This library solves these problems with a simple API to drive multiple ZC-SSR's in an application.  Zero cross is detected, and a dithering pattern is used so that very fine average power can be delivered.  The period of the PWM cycle can be short (even 1 pulse) and the dither (up to 16 bit) adds a flicker which provides an accurate average power level.

## Dithering: choosing `period` and `dither`

The output is built from blocks of `period` half-cycles.  In each block the SSR is on for the first *n* half-cycles, where *n* is either ⌊duty × period⌋ or one more.  Which blocks get the extra half-cycle is decided by a bit-reversed counter, which spreads them as evenly as possible over 2<sup>dither</sup> blocks.  The whole pattern repeats every

> **dither cycle = period × 2<sup>dither</sup> half-cycles**

**Choose `period` and `dither` so that the dither cycle is a factor of the window over which you need accurate average power**, i.e. the window is a whole number of dither cycles.  Then, while the duty is held constant:

* **Every window of one dither cycle, wherever it starts, receives the requested energy rounded to the nearest half-cycle.**  Since an SSR can only deliver whole half-cycles, no switching pattern can do better.  As a fraction of full power, the error over any whole number of dither cycles is at most `getResolution()` = 1 / (period × 2<sup>dither+1</sup>).  (The duty value is itself rounded to 16 bits first, which adds at most 1/131072 of full power.  That only shows up with very long dither cycles.)
* Each aligned sub-block of period × 2<sup>k</sup> half-cycles (k < dither) is within one half-cycle of its share, so the power is spread evenly inside the window instead of being bunched up.
* Windows that are *not* a whole number of dither cycles have no such guarantee.  They can be off by a few half-cycles, growing slowly (roughly with log<sub>2</sub> of the number of blocks).

Examples (60 Hz mains gives 120 half-cycles per second; 50 Hz gives 100):

| Accurate over | Mains | `period` | `dither` | Dither cycle | `getResolution()` |
|---|---|---|---|---|---|
| 1 s | 60 Hz | 120 | 0 | 120 half-cycles | ±0.42 % (plain 1 s PWM) |
| 1 s | 60 Hz | 15 | 3 | 15 × 8 = 120 | ±0.42 %, on-time spread over eight ⅛ s blocks |
| 1 s | 50 Hz | 25 | 2 | 25 × 4 = 100 | ±0.5 % |
| 1 min | 60 Hz | 225 | 5 | 225 × 32 = 7200 | ±0.007 % |
| ~9 min | 60 Hz | 1 | 16 | 65536 | ±0.0008 %, but only over ~9 minute windows |

These figures were checked by simulating the library's exact algorithm over random duty values.

A larger dither cycle gives finer resolution but only over a longer window.  Pick the window your process actually averages over: for example, the thermal time constant of a heater.

Because the library switches individual half-cycles, an odd number of on half-cycles can draw slightly more current on one polarity than the other (a small DC component).  That is harmless for resistive heaters but makes this unsuitable for transformers and motors.

## Supported boards

AVR boards with an ATmega Timer0: Uno, Nano, Pro Mini, Mega, Leonardo, Micro and similar.  The library has no other dependencies.

For timing, it borrows the Timer0 compare-B interrupt.  Arduino already runs Timer0 for `millis()`/`micros()` and uses only its overflow interrupt, so the library changes no timer settings.  `millis()`, `delay()`, `analogWrite()` on every pin, `Servo` and `tone()` all keep working.  The only conflict is with another library that also defines `TIMER0_COMPB_vect`; the sketch would fail to link with a "multiple definition" error.

## Installation

- Arduino IDE (Library Manager)
  1. Open Tools → Manage Libraries… (or Sketch → Include Library → Manage Libraries…).
  2. Search for “ACZCPWM” and click Install.
  3. Examples will appear under File → Examples → ACZCPWM.

- Arduino CLI

```bash
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib update-index
arduino-cli lib install ACZCPWM
# Compile the basic example for Arduino Uno
arduino-cli compile --fqbn arduino:avr:uno examples/ACZCPWM_Basic/ACZCPWM_Basic.ino
```

- PlatformIO (optional)

Add to your `platformio.ini`:

```ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
lib_deps =
  wmacevoy/ACZCPWM
```

If the library is not yet available in the PlatformIO registry, you can replace `wmacevoy/ACZCPWM` with the Git URL `https://github.com/wmacevoy/ACZCPWM`.

## Wiring

> **WARNING: This project works with mains voltage (120/230 V AC), which can kill you.**
> Build the mains side on a proper board inside an enclosure, never on a solderless breadboard.
> Unplug it before touching anything.  If you are not trained to work with mains wiring, get help from someone who is.
> NO WARRANTY: you use this information at your own risk.

The library needs two things from the hardware: a zero-cross signal on an interrupt pin, and an output pin driving a zero-cross solid state relay (SSR).  The zero-cross signal **must be galvanically isolated** from mains.  Never connect an Arduino pin to mains through resistors alone.

### Zero-cross detector (H11AA1 optocoupler)

The H11AA1 is an optocoupler with two LEDs connected in reverse parallel, so it conducts on both halves of the AC cycle.  The phototransistor is on for most of each half-cycle and turns off briefly as the line voltage passes through zero.  With a pull-up resistor, this gives a short HIGH pulse at every zero cross (100 or 120 per second).

```
   MAINS SIDE (dangerous)       ║ isolation ║   ARDUINO SIDE (low voltage)
                                ║           ║
                          +-----------------------+
 AC hot ---[R1]---[R2]----| 1  LED pair    base 6 |--- (leave open)
                          |                       |
 AC neutral --------------| 2         collector 5 |---+------------ Pin 2
                          |                       |   |
                          | 3  (NC)     emitter 4 |-+ +--[47kΩ]---- +5V (or 3.3V)
                          +-----------------------+ |
                                ║           ║       +-------------- GND
```

| Part | 120 V / 60 Hz | 230 V / 50 Hz |
|------|---------------|---------------|
| R1, R2 (in series) | 22 kΩ, ½ W each | 47 kΩ, 1 W each |
| Pull-up (pin 5 to Vcc) | 47 kΩ | 47 kΩ |
| Optocoupler | H11AA1 | H11AA1 |

Notes:

* **Two series resistors** split the line voltage so that each one stays well within its voltage rating, and if one fails short the other still limits the current.  Use flameproof metal-film resistors with a voltage rating of at least 350 V.
* **Keep the pulse under 4 ms.** The library accepts the first edge of each zero cross and ignores any others for the next 4 ms.  The HIGH pulse at each zero cross must be shorter than that, or its trailing edge will be counted as an extra crossing.  The values above give roughly 1.1 ms (120 V / 60 Hz) and 1.4 ms (230 V / 50 Hz) even with a worst-case optocoupler, so there is plenty of margin.  A square-wave detector (for example a low-voltage transformer into a divider) also works.
* **Fail-safe.** If no zero cross is seen for about 30 ms (a failed or disconnected detector), the library turns every SSR output off.  Outputs also stay off at power-up until zero crosses are seen.  Control resumes automatically when crossings return.
* The pull-up is required.  The library sets the pin to `INPUT`, not `INPUT_PULLUP`.  On a 3.3 V board, pull up to 3.3 V.
* Use a pin that supports external interrupts (pin 2 or 3 on an Uno or Nano).
* Keep mains wiring physically separated from the low-voltage side.  The H11AA1 carries the isolation, so don't bridge it with wires, ground connections or close traces.
* A ready-made "AC zero-cross detector" module built around an H11AA1 or similar optocoupler is fine as well, as long as its output is a short pulse at each zero cross.

### Solid state relay

* Arduino output pin (any digital pin) → SSR control **+**
* Arduino GND → SSR control **−**
* Use a **zero-cross** SSR; a random-fire SSR will work poorly.  Its load side switches mains to your load; choose one rated for the load current and give it a suitable heat sink.

All SSRs driven by the library must switch loads on the same AC phase as the zero-cross detector.

## Coding

Near the top of your sketch, include the library (in the IDE you can use Sketch → Include Library):

```c++
#include <ACZCPWM.h>
```

Now create as many pwm controllers as you need by
giving them useful names:

```c++
// must support interrupt-on-change
const int zeroCrossDetectPin = 2;

const int heater1Pin = 13; // any digital pin to control relay
const int heater1Period = 120; // default value (1 second in US)
const int heater1Dither = 0; // default value (no flicker)

const int heater2Pin = 12;
const int heater2Period = 1; // smallest value
const int heater2Dither = 16; // max value

ACZCPWM heater1;
ACZCPWM heater2;

```

In your `setup()`, set them up:

```c++
void setup() {
     Serial.begin(9600);
     heater1.setup(zeroCrossDetectPin,
                   heater1Pin,heater1Period,heater1Dither);
     Serial.print("heater1 resolution: ");
     Serial.println(heater1.getResolution(),6);

     heater2.setup(zeroCrossDetectPin,
                   heater2Pin,heater2Period,heater2Dither);
     Serial.print("heater2 resolution: ");
     Serial.println(heater2.getResolution(),6);
}

```
They are initially off.  In your `loop()` you can then adjust the duty as needed:
```c++
void loop() {
   heater1.setDuty(analogRead(0)/1023.0);
   heater2.setDuty(analogRead(1)/1023.0);   
}

```
Enjoy.


[1] http://www.crydom.com/en/tech/newsletters/solid%20statements%20-%20ssrs%20switching%20types.pdf

[2] http://www.te.com/commerce/DocumentDelivery/DDEController?Action=srchrtrv&DocNm=13C3206_AppNote&DocType=CS&DocLang=EN

[3] https://www.sparkfun.com/products/13015
