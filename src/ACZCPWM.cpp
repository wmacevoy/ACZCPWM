#include <Arduino.h>

#include <stdint.h>
#include <ACZCPWM.h>

#if !defined(__AVR__) || !defined(TIMSK0) || !defined(OCIE0B) || !defined(TIMER0_COMPB_vect)
#error "ACZCPWM needs an AVR with Timer0 compare B (Uno, Nano, Mega, Leonardo, ...)"
#endif

static uint16_t reverse(uint16_t bits);

ACZCPWM* ACZCPWM::head = 0;
volatile bool ACZCPWM::armed = false;
volatile bool ACZCPWM::failsafe = true;
volatile bool ACZCPWM::primed = false;
volatile uint32_t ACZCPWM::lastCrossMicros = 0;

ACZCPWM::ACZCPWM() {
  active = false;
  period = 1;
  dither = 0;
  duty = 0;
  level = 0;
  sigmaDelta = false;
  sigma = 0x8000;
  chain = head;
  head = this;
}

ACZCPWM::~ACZCPWM() {
  noInterrupts(); // tick() walks this list from an interrupt
  if (active) digitalWrite(ssrControlPin, LOW);
  active = false;
  for (ACZCPWM **p=&head; *p != 0; p=&((*p)->chain)) {
    if (*p == this) { *p=chain; break; }
  }
  interrupts();
}

//
// Zero-cross timing
//
// cross() runs on every edge (CHANGE) of the zero-cross detector.  The
// first edge of a crossing is accepted; any further edges within
// CROSS_LOCKOUT_US of it (noise, or the other edge of a detector pulse)
// are ignored.  An accepted edge arms the controllers.
//
// tick() runs from the Timer0 compare-B interrupt, about every 1.024 ms.
// Timer0 is the timer Arduino already runs for millis()/micros(); only its
// overflow interrupt is used by the core, so enabling compare B adds a tick
// without changing any timer settings (analogWrite on pins 5/6 still works).
//
// The first tick at least PULSE_DELAY_US after an accepted edge calls
// pulse() on every controller, so pulse() runs once per crossing, 4-5 ms
// after the accepted edge.  That is mid-half-cycle: after the zero cross
// that was just detected and before the next one (8.33 ms at 60 Hz, 10 ms
// at 50 Hz), where a zero-cross SSR actually switches.  The exact phase
// does not matter.
//
// Detector requirement, for a pulse-style detector (e.g. H11AA1, HIGH for
// width w around each zero cross):
//
//     w < CROSS_LOCKOUT_US (4 ms)   so the trailing edge is ignored, and
//                                   pulse() lands after the zero cross
//
// A square-wave detector (one edge per crossing, e.g. from a low-voltage
// transformer) works the same way.
//
// Fail-safe: if no crossing is accepted for FAILSAFE_US (30 ms, about three
// missed half-cycles), every SSR output is driven LOW (off) so a failed or
// disconnected detector cannot leave a load stuck on.  Outputs also start
// in fail-safe.  Control resumes once two crossings arrive within
// FAILSAFE_US of each other, so a single stray edge cannot switch a load on.
// "primed" records that lastCrossMicros holds a real recent crossing; it is
// cleared on entering fail-safe, so a stale lastCrossMicros (at power-up, or
// after micros() wraps every ~71 minutes) is never mistaken for one.
//
static const uint32_t CROSS_LOCKOUT_US = 4000;
static const uint32_t PULSE_DELAY_US = 4000;
static const uint32_t FAILSAFE_US = 30000;

ISR(TIMER0_COMPB_vect)
{
  ACZCPWM::tick();
}

void ACZCPWM::tick()
{
  uint32_t since = micros() - lastCrossMicros;
  if (since >= FAILSAFE_US) {
    armed = false;
    primed = false;
    if (!failsafe) {
      failsafe = true;
      for (ACZCPWM *p=head; p!=0; p=p->chain) {
        if (p->active) digitalWrite(p->ssrControlPin, LOW);
      }
    }
  } else if (armed && since >= PULSE_DELAY_US) {
    armed = false;
    if (!failsafe) {
      for (ACZCPWM *p=head; p!=0; p=p->chain) {
        if (p->active) p->pulse();
      }
    }
  }
}

bool ACZCPWM::acPresent()
{
  return !failsafe;
}

void ACZCPWM::cross()
{
  uint32_t now = micros();
  uint32_t since = now - lastCrossMicros;
  if (primed && since < CROSS_LOCKOUT_US) return;
  lastCrossMicros = now;
  if (primed && since < FAILSAFE_US) failsafe = false;
  primed = true;
  armed = true;
}

void ACZCPWM::setup(uint8_t _zeroCrossDetectPin, uint8_t _ssrControlPin, uint16_t _period, uint8_t _dither, bool _fullCycle) {
  noInterrupts();
  zeroCrossDetectPin = _zeroCrossDetectPin;
  ssrControlPin = _ssrControlPin;
  period = _period;
  if (_dither > 16) _dither=16;
  dither = _dither;
  fullCycle = _fullCycle;
  secondHalf = false;
  crossCounter = 0;
  ditherCounter = 0;
  duty=0;
  level=0;
  sigma=0x8000;
  pinMode(ssrControlPin,OUTPUT);
  pinMode(zeroCrossDetectPin,INPUT);
  attachInterrupt(digitalPinToInterrupt(zeroCrossDetectPin), cross, CHANGE);
  TIMSK0 |= _BV(OCIE0B); // piggyback on the millis() timer, see tick()
  active = true;
  interrupts();
}

//
// Sigma-delta mode: an alternative to dithered PWM, better suited to a duty
// that changes often (e.g. set by a PID loop).  Each unit adds the duty to
// an accumulator; when it reaches one whole unit the output is on for that
// unit and one unit is subtracted.  period and dither are ignored.  While
// the duty is constant every window of W units, wherever it starts, is
// within one unit of duty * W, and when the duty changes the remainder is
// carried over, so the total energy delivered since setup() stays within
// half a unit of the total requested.  See docs/dithering.md.
//
// Can be called before or after setup(); the current duty is kept.
//
void ACZCPWM::setSigmaDelta(bool enable) {
  noInterrupts();
  sigmaDelta = enable;
  sigma = 0x8000; // start half full: the first units round to nearest
  interrupts();
  setDutyFixed16_16(level);
}

double ACZCPWM::getDuty() const {
  if (sigmaDelta) return duty / 65536.0;
  return duty / (65536.0 * period); // duty holds period * value in 16.16
}

double ACZCPWM::getResolution() const {
  if (sigmaDelta) return 1.0/131072.0; // half of the 16-bit duty step
  return 1.0/(period*pow(2,dither+1));
}

void ACZCPWM::setDutyFixed16_16(uint32_t value) {
  if (value > 0x10000) {
    value = 0x10000;
  }
  level = value;
  if (sigmaDelta) {
    noInterrupts();
    duty=value;
    interrupts();
    return;
  }
  value = period*value;
  if (dither < 16) {
    value = ((value >> (16-dither))+((value >> (15-dither))&1)) << (16-dither);
  }
  //  if (value != duty) {
  //    duty=value;
  //  }
  noInterrupts();
  duty=value;
  interrupts();
}

void ACZCPWM::setDuty(double value) {
  if (!(value > 0)) value = 0; // also catches NaN
  if (value > 1) value = 1;
  setDutyFixed16_16((value*65536.0)+0.5); // 1.0 -> 0x10000, fully on
}

//
// Called once per zero cross.  The unit of switching is one half-cycle, or,
// in full-cycle mode (the default), one whole AC cycle: the decision is
// made on every second crossing and held for both halves, so every on-run
// has as many positive as negative half-cycles and the load sees no DC.
// period counts units, and the dither cycle is period * 2^dither units.
// In sigma-delta mode period and dither are not used.
//
void ACZCPWM::pulse()
{
  if (fullCycle) {
    secondHalf = !secondHalf;
    if (secondHalf) return; // keep the output for the second half
  }
  uint32_t _duty=duty;
  bool on;
  if (sigmaDelta) {
    sigma += _duty;           // _duty <= 0x10000, so sigma < 0x20000
    on = sigma >= 0x10000;
    if (on) sigma -= 0x10000;
  } else {
    if (++crossCounter >= period) {
      crossCounter = 0;
      ditherCounter=reverse(reverse(ditherCounter)+1);
    }
    on = crossCounter < (_duty>>16)+((_duty&0xFFFF)>ditherCounter);
  }
  digitalWrite(ssrControlPin,on);
}

static const uint8_t reverseTable[] = {
  0x00, 0x80, 0x40, 0xC0, 0x20, 0xA0, 0x60, 0xE0, 0x10, 0x90, 0x50, 0xD0, 0x30, 0xB0, 0x70, 0xF0,
  0x08, 0x88, 0x48, 0xC8, 0x28, 0xA8, 0x68, 0xE8, 0x18, 0x98, 0x58, 0xD8, 0x38, 0xB8, 0x78, 0xF8,
  0x04, 0x84, 0x44, 0xC4, 0x24, 0xA4, 0x64, 0xE4, 0x14, 0x94, 0x54, 0xD4, 0x34, 0xB4, 0x74, 0xF4,
  0x0C, 0x8C, 0x4C, 0xCC, 0x2C, 0xAC, 0x6C, 0xEC, 0x1C, 0x9C, 0x5C, 0xDC, 0x3C, 0xBC, 0x7C, 0xFC,
  0x02, 0x82, 0x42, 0xC2, 0x22, 0xA2, 0x62, 0xE2, 0x12, 0x92, 0x52, 0xD2, 0x32, 0xB2, 0x72, 0xF2,
  0x0A, 0x8A, 0x4A, 0xCA, 0x2A, 0xAA, 0x6A, 0xEA, 0x1A, 0x9A, 0x5A, 0xDA, 0x3A, 0xBA, 0x7A, 0xFA,
  0x06, 0x86, 0x46, 0xC6, 0x26, 0xA6, 0x66, 0xE6, 0x16, 0x96, 0x56, 0xD6, 0x36, 0xB6, 0x76, 0xF6,
  0x0E, 0x8E, 0x4E, 0xCE, 0x2E, 0xAE, 0x6E, 0xEE, 0x1E, 0x9E, 0x5E, 0xDE, 0x3E, 0xBE, 0x7E, 0xFE,
  0x01, 0x81, 0x41, 0xC1, 0x21, 0xA1, 0x61, 0xE1, 0x11, 0x91, 0x51, 0xD1, 0x31, 0xB1, 0x71, 0xF1,
  0x09, 0x89, 0x49, 0xC9, 0x29, 0xA9, 0x69, 0xE9, 0x19, 0x99, 0x59, 0xD9, 0x39, 0xB9, 0x79, 0xF9,
  0x05, 0x85, 0x45, 0xC5, 0x25, 0xA5, 0x65, 0xE5, 0x15, 0x95, 0x55, 0xD5, 0x35, 0xB5, 0x75, 0xF5,
  0x0D, 0x8D, 0x4D, 0xCD, 0x2D, 0xAD, 0x6D, 0xED, 0x1D, 0x9D, 0x5D, 0xDD, 0x3D, 0xBD, 0x7D, 0xFD,
  0x03, 0x83, 0x43, 0xC3, 0x23, 0xA3, 0x63, 0xE3, 0x13, 0x93, 0x53, 0xD3, 0x33, 0xB3, 0x73, 0xF3,
  0x0B, 0x8B, 0x4B, 0xCB, 0x2B, 0xAB, 0x6B, 0xEB, 0x1B, 0x9B, 0x5B, 0xDB, 0x3B, 0xBB, 0x7B, 0xFB,
  0x07, 0x87, 0x47, 0xC7, 0x27, 0xA7, 0x67, 0xE7, 0x17, 0x97, 0x57, 0xD7, 0x37, 0xB7, 0x77, 0xF7,
  0x0F, 0x8F, 0x4F, 0xCF, 0x2F, 0xAF, 0x6F, 0xEF, 0x1F, 0x9F, 0x5F, 0xDF, 0x3F, 0xBF, 0x7F, 0xFF
};

static uint16_t reverse(uint16_t bits)
{
  return (reverseTable[bits&0xFF]<<8)|reverseTable[bits>>8];
}


