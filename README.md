# ACZCPWM

**Slides:** [ACZCPWM: precise kiln control with inexpensive parts](https://wmacevoy.github.io/ACZCPWM/), an overview built around a glass kiln's annealing profile.

**Motivating project:** [kiln](https://github.com/wmacevoy/kiln), the glass kiln controller this library was written for.  It is an Arduino sketch with a MAX31855 thermocouple, PID control, and a serial command interface for entering and saving firing profiles (`profile=0s 100f 1h45m 1000f ...`).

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

The library switches power in whole **units**.  By default a unit is one full AC cycle (60 per second on 60 Hz mains, 50 on 50 Hz).  With `fullCycle = false` it is one half-cycle; see [Full-cycle switching](#full-cycle-switching-default) for why full cycles are the default.

The output is built from blocks of `period` units.  In each block the SSR is on for the first *n* units, where *n* is either ⌊duty × period⌋ or one more.  Which blocks get the extra unit is decided by a bit-reversed counter, which spreads them as evenly as possible over 2<sup>dither</sup> blocks.  The whole pattern repeats every

> **dither cycle = period × 2<sup>dither</sup> units**

**Choose `period` and `dither` so that the dither cycle is a factor of the window over which you need accurate average power**, i.e. the window is a whole number of dither cycles.  Then, while the duty is held constant:

* **Every window of one dither cycle receives the requested energy rounded to the nearest unit.**  Since an SSR can only deliver whole units, no switching pattern can do better.  As a fraction of full power, the error over any whole number of dither cycles is at most `getResolution()` = 1 / (period × 2<sup>dither+1</sup>).  In full-cycle mode this holds for windows that start on a cycle boundary.  A window that starts halfway through a cycle splits one unit at each end, so its error is at most one unit (2 × `getResolution()`).  The duty value is itself rounded to 16 bits first, which adds at most 1/131072 of full power; that only shows up with very long dither cycles.
* Each aligned sub-block of period × 2<sup>k</sup> units (k < dither) is within one unit of its share, so the power is spread evenly inside the window instead of being bunched up.
* Windows that are *not* a whole number of dither cycles have no such guarantee.  They can be off by a few units, growing slowly (roughly with log<sub>2</sub> of the number of blocks).

Examples with the default full-cycle switching:

| Accurate over | Mains | `period` | `dither` | Dither cycle | `getResolution()` |
|---|---|---|---|---|---|
| 1 s | 60 Hz | 60 | 0 | 60 cycles | ±0.83 % (plain 1 s PWM) |
| 1 s | 60 Hz | 15 | 2 | 15 × 4 = 60 | ±0.83 %, on-time spread over four ¼ s blocks |
| 1 s | 50 Hz | 25 | 1 | 25 × 2 = 50 | ±1 % |
| 1 min | 60 Hz | 225 | 4 | 225 × 16 = 3600 | ±0.014 % |
| ~18 min | 60 Hz | 1 | 16 | 65536 | ±0.0008 %, but only over ~18 minute windows |

A larger dither cycle gives finer resolution but only over a longer window.  Pick the window your process actually averages over: for example, the thermal time constant of a heater.  With `fullCycle = false` the same settings count half-cycles, so each window is half as long at the same `getResolution()`.

These figures were checked by simulating the library's exact algorithm over random duty values.  The proofs, and pointers to the established engineering work this builds on (burst firing, binary rate multipliers, van der Corput sequences, ordered dithering), are in [docs/dithering.md](docs/dithering.md).

### Full-cycle switching (default)

Switching single half-cycles can put more positive than negative half-cycles through the load.  The worst case is simple: at 50 % duty with `period = 1`, half-cycle switching turns on every second half-cycle, which is always the same polarity.  The load then sees half-wave rectified current, a large DC component (in simulation: 600 positive and 0 negative half-cycles over 10 s).  DC like that saturates transformers and motor windings, which then overheat and draw excess current.  It also puts DC on the supply, which utilities limit.

In full-cycle mode, the default, the library decides once per AC cycle and holds that decision for both halves.  Every on-period is then a whole number of complete cycles, so positive and negative half-cycles are always balanced: in simulation, the imbalance over any span never exceeds one half-cycle.

The cost is resolution.  Each unit is twice as long, so for the same window `getResolution()` is half as fine (or, for the same resolution, the window is twice as long).  For a purely resistive load such as a heater, where you want the finest resolution and DC is not a concern for the load itself, pass `false` as the last argument to `setup()`.

### Sigma-delta mode (`setSigmaDelta()`)

Dithered PWM is exact over a window you choose, as long as the duty is held for that window.  When something else changes the duty often, such as a PID loop updating every second, the rounding error of each setting is simply lost, and the lost errors add up.  For that case call

```c++
heater.setSigmaDelta();   // after or before setup(); setSigmaDelta(false) switches back
```

In sigma-delta mode each unit adds the duty to an accumulator.  When the accumulator reaches one whole unit, the SSR is on for that unit and one unit is subtracted.  `period` and `dither` are not used, and the duty has the full 16-bit resolution (`getResolution()` = 1/131072).  This is first-order sigma-delta modulation, the same idea as Bresenham's line algorithm.  It guarantees:

* **Total energy:** at every unit boundary, the energy delivered since `setup()` is within ½ unit of the total requested, even as the duty changes.  The remainder is carried forward, never lost.  (In full-cycle mode a unit is a whole cycle; counted half-cycle by half-cycle the error stays under one cycle.)
* **Any window:** every window of W units, wherever it starts, is within one unit of the requested energy (while the duty is constant, within one unit of duty × W).

Full-cycle switching applies as before.  In a simulation of a PID-like duty that changed every second for 100 s (60 Hz, full cycles), sigma-delta stayed within 0.5 cycle of the requested total energy throughout.  Dithered PWM with `period = 60` drifted by up to 19 cycles, because each second's ±½-cycle rounding error was dropped.  A PID's integral term corrects that drift eventually; sigma-delta avoids it.

Choose dithered PWM when the duty is held over a window you can name: it is optimal over that window (½ unit) and switches the SSR less often.  Choose sigma-delta when the duty changes often or every window matters.  The [Oven example](examples/ACZCPWM_Oven/ACZCPWM_Oven.ino) uses sigma-delta.

Other implementations of the same idea: [GyverDimmer](https://github.com/GyverLibs/GyverDimmer)'s `DimmerBres` (Arduino, Bresenham steps from your zero-cross interrupt, 8-bit, half-cycles) and ESPHome's [sigma_delta_output](https://esphome.io/components/output/sigma_delta_output.html) (clocked by a timer rather than by zero crossings).  ACZCPWM's version adds full-cycle switching, 16-bit duty, the zero-cross timing and the detector fail-safe.  The proof is in [docs/dithering.md](docs/dithering.md#sigma-delta-mode).

## Examples

* **ACZCPWM_Basic**: one SSR following a three-minute duty ramp.
* **ACZCPWM_Oven**: a trimmed-down version of the [kiln](https://github.com/wmacevoy/kiln) controller: MAX31855 thermocouple, PID and a firing table.
* **ACZCPWM_LiFePO4**: cold-weather charge control for a LiFePO4 pack charged from the 24 V AC solenoid line of a heating zone, for example one heating a shed or a livestock waterer that sits below freezing except when in use.  The line is live only while the zone calls for heat; `acPresent()` tells the sketch when.  Below 2 °C the charger is off and the whole source heats the pack; from 3.5 °C the charger runs and part of the source holds the pack at 4 °C.  It uses sigma-delta mode.  Full-cycle switching matters here: half-cycle switching would put DC through the heating transformer.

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

| Part | 120 V / 60 Hz | 230 V / 50 Hz | 24 V AC (heating or sprinkler control) |
|------|---------------|---------------|---------------|
| R1, R2 (in series) | 22 kΩ, ½ W each | 47 kΩ, 1 W each | 2.2 kΩ, ¼ W each |
| Pull-up (pin 5 to Vcc) | 47 kΩ | 47 kΩ | 47 kΩ |
| Optocoupler | H11AA1 | H11AA1 | H11AA1 |

Notes:

* **Two series resistors** split the line voltage so that each one stays well within its voltage rating, and if one fails short the other still limits the current.  Use flameproof metal-film resistors with a voltage rating of at least 350 V.
* **Keep the pulse under 4 ms.** The library accepts the first edge of each zero cross and ignores any others for the next 4 ms.  The HIGH pulse at each zero cross must be shorter than that, or its trailing edge will be counted as an extra crossing.  The values above give roughly 1.1 ms (120 V / 60 Hz) and 1.4 ms (230 V / 50 Hz) even with a worst-case optocoupler, so there is plenty of margin.  A square-wave detector (for example a low-voltage transformer into a divider) also works.
* **Fail-safe.** If no zero cross is seen for about 30 ms (a failed or disconnected detector), the library turns every SSR output off.  Outputs also stay off at power-up until zero crosses are seen.  Control resumes automatically when crossings return.  `ACZCPWM::acPresent()` reports the same state, so a sketch can tell whether the AC source is there.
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
const int heater1Period = 60; // default value (1 second at 60 Hz)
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
An optional fifth argument to `setup()` selects full-cycle switching (`true`, the default) or half-cycle switching (`false`); see [Dithering](#dithering-choosing-period-and-dither).  For a duty that changes often (for example from a PID loop), call `setSigmaDelta()` after `setup()`; see [Sigma-delta mode](#sigma-delta-mode-setsigmadelta).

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
