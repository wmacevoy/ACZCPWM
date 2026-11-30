# Dithered whole-cycle PWM: what ACZCPWM guarantees, and why

ACZCPWM was written for a glass kiln controller ([kiln](https://github.com/wmacevoy/kiln)).  It controls a zero-cross solid state relay, so power can only be delivered in whole **units**: one full AC cycle by default (`fullCycle = true`), or one half-cycle (`fullCycle = false`). This note states exactly how accurately the library places those units and proves it. It also points to the established engineering work the method belongs to.

## The algorithm

Let

* $N$ = `period`, the number of units in a block,
* $d$ = `dither`, and $P = 2^d$, the number of blocks in a **dither cycle** of $NP$ units,
* $D \in [0,1]$ = the requested duty,
* $n$ = $D \cdot N P$ rounded to the nearest integer: the requested energy per dither cycle, in units. (The library rounds the duty to 16 bits first, which can add up to $1/131072$ of full power.)

Split $n = A P + B$ with $A = \lfloor n / P \rfloor$ and $0 \le B < P$. (If $n = NP$, then $A = N$ and $B = 0$.)

Number the blocks $c = 0, 1, 2, \ldots$ and let $R_d(x)$ be the $d$-bit reversal of $x$. Block $c$ is switched on for its first

$$N_1(c) = A + [\,R_d(c \bmod P) < B\,]$$

units and off for the rest, where $[\cdot]$ is 1 when the condition holds and 0 otherwise. This is what `ACZCPWM::pulse()` does: `crossCounter` is the position in the block, `ditherCounter` holds $R(c)$ in 16 bits, and `setDutyFixed16_16()` rounds $n$ to $d$ bits.

## Theorem 1: every dither cycle is exact

> While the duty is constant, every window of $NP$ consecutive units, wherever it starts, contains exactly $n$ on-units.

**Proof.** $R_d$ is a permutation of $\{0, \ldots, P-1\}$, so among any $P$ consecutive blocks exactly $B$ satisfy $R_d(c \bmod P) < B$. Those blocks therefore hold $AP + B = n$ on-units. The on/off pattern repeats with period $NP$ units, so a window of $NP$ units that starts partway through a block holds the same units as an aligned one, just rotated. It also contains exactly $n$. ∎

**Corollary (optimality).** Over a window of $NP$ units, the error is $|n - DNP| \le \tfrac12$ unit, or at most $1/(2NP)$ of full power. That is `getResolution()`. No switching pattern can do better: the number of on-units in a window is an integer, and rounding gives the integer nearest to $DNP$.

Put plainly: **choose `period` and `dither` so that the dither cycle $NP$ is a factor of the window you need accurate power over.** Every such window then gets the requested energy rounded to the nearest unit.

In full-cycle mode the units are pairs of half-cycles. A window that starts halfway through a cycle splits one unit at each end, so its error can be up to one full unit.

## Theorem 2: the energy is spread evenly inside the cycle

> For every $k \le d$, each aligned run of $2^k$ blocks (blocks $m 2^k, \ldots, m 2^k + 2^k - 1$) contains within one unit of its share $n \cdot 2^k / P$:
> $$\left|\ \text{on-units} - \frac{n\,2^k}{P}\ \right| < 1 .$$

**Proof.** Write a block number in the run as $c = m 2^k + j$ with $0 \le j < 2^k$. In $d$ bits, $j$ is the low $k$ bits of $c$ and $m \bmod 2^{d-k}$ is the high $d-k$ bits, so reversing gives

$$R_d(c \bmod P) = R_k(j)\, s + r, \qquad s = 2^{d-k},\quad r = R_{d-k}(m \bmod 2^{d-k}),\quad 0 \le r < s .$$

As $j$ runs over the run, $R_k(j)$ takes every value $u \in \{0, \ldots, 2^k - 1\}$ once. The number of extra units is therefore

$$\#\{u : u s + r < B\} = \max\!\left(0, \left\lceil \tfrac{B - r}{s} \right\rceil\right).$$

Since $0 \le r < s$, we have $(B - r)/s \in (B/s - 1,\ B/s]$, so this count is $\lfloor B/s \rfloor$ or $\lceil B/s \rceil$, and it differs from $B/s$ by less than 1. The run has $A 2^k$ further on-units, and the share is $n 2^k / P = A 2^k + B/s$. ∎

So the extra units are not bunched up. Every half, quarter, eighth and so on of the dither cycle carries its share, to within one unit. This is the "self-tuning" property: a controller that looks at a shorter, aligned window still sees nearly the right power.

## What is not guaranteed

Windows that are not a whole number of dither cycles, and not aligned power-of-two runs of blocks, have no such bound. Their error grows slowly with the number of blocks, roughly like $\log_2$ of it. In simulation with `period = 1`, `dither = 10` it reached about 3.4 units.

First-order sigma-delta modulation (an error accumulator, as in Bresenham's line algorithm) is the natural comparison:

| | Bit-reversal dither (default) | First-order sigma-delta (`setSigmaDelta()`) |
|---|---|---|
| Window of one dither cycle | nearest unit, $\le \tfrac12$ unit (optimal) | $< 1$ unit |
| Arbitrary window | grows like $\log$ of its length | $< 1$ unit |
| Total energy as the duty changes | each setting's rounding error is lost, and the losses add up | within $\tfrac12$ unit of the total requested |
| State | a counter; the pattern depends only on the duty | an accumulator that carries error across duty changes |
| Structure | PWM blocks of `period` units; plain PWM when `dither = 0` | no block structure; switches more often |

Bit reversal is the better fit when the duty is held steady over a window you can name.  Sigma-delta is better when every window matters equally, or when the duty changes often, as it does under a PID loop that updates every second.  For a kiln either is far finer than the thermocouple can resolve, and the PID's integral term absorbs the rest.

ACZCPWM offers both; sigma-delta is selected with `setSigmaDelta()` (next section).  Other sigma-delta style implementations for AC loads include [GyverDimmer](https://github.com/GyverLibs/GyverDimmer)'s `DimmerBres` (Arduino Library Manager): a Bresenham counter stepped from the zero-cross interrupt, 8-bit, switching half-cycles.  There is also ESPHome's [sigma_delta_output](https://esphome.io/components/output/sigma_delta_output.html), which is clocked by its own `update_interval` rather than by the zero crossings.

## Sigma-delta mode

With `setSigmaDelta()`, unit $i$ ($i = 1, 2, \ldots$) adds its duty $D_i = d_i / 2^{16}$ (with $0 \le d_i \le 2^{16}$ the 16-bit duty in force) to an accumulator that starts at $\tfrac12$.  If the accumulator reaches 1, the unit is on and 1 is subtracted.  This is `ACZCPWM::pulse()` with `sigma` holding the accumulator in 16.16 fixed point, so the arithmetic is exact.

### Theorem 3: total energy and every window

> Let $S_k = D_1 + \cdots + D_k$ be the energy requested in the first $k$ units and $C_k$ the number of on-units among them.  Then
> $$C_k = \left\lfloor S_k + \tfrac12 \right\rfloor, \qquad\text{so}\qquad -\tfrac12 < C_k - S_k \le \tfrac12 .$$
> Hence any window of units $a+1, \ldots, b$, wherever it starts and however the duty changes inside it, has $|(C_b - C_a) - (S_b - S_a)| < 1$.

**Proof.** By induction the accumulator after unit $k$ is the fractional part of $S_k + \tfrac12$, and $C_k$ is its integer part.  This holds at $k = 0$.  Adding $D_{k+1} \le 1$ raises the value by at most 1, so the integer part rises by 0 or 1; it rises exactly when the accumulator reaches 1, which is when the unit is on and 1 is subtracted.  The window bound is the difference of two errors in $(-\tfrac12, \tfrac12]$. ∎

With a constant duty, a window of $W$ units is within one unit of $DW$, and windows that start at the first unit are within half a unit, the optimum.  The difference from bit reversal shows when the duty changes.  Each setting of a dithered PWM is rounded on its own, and those errors are never paid back.  In simulation (a PID-like duty changing every 60 units, 100 changes, full cycles), the total-energy error reached 19 units with `period = 60, dither = 0` and 12 units with `period = 4, dither = 5`, against at most $\tfrac12$ for sigma-delta, which Theorem 3 guarantees.

## Verification

* Both theorems were checked exhaustively for $d \le 6$, $N \le 5$ and every $n$: 606,460 windows, with no failures. The worst Theorem 2 error was 0.984 units.
* The library's exact code path, including 16-bit duty rounding, was simulated for the settings in the README's table, in both half-cycle and full-cycle modes.
* Sigma-delta mode's integer arithmetic was simulated with random constant duties (every window within one unit, worst 0.9988) and with random duty changes (total-energy error at most 0.5, every window under one unit).

## Related work in electrical engineering

None of this is new.  ACZCPWM is an application of these established techniques to zero-cross SSRs on a small microcontroller.

* **Burst firing / integral-cycle control.** Switching heaters in whole AC cycles to avoid the noise of phase control is long-standing practice with thyristors and SSRs. Examples: *Burst firing control apparatus* [US 3,543,138](https://patents.google.com/patent/US3543138); *burst length proportioning* [US 3,633,094](https://uspto.report/patent/grant/3633094); *Integral cycle thyristor power controller* [US 3,761,800](https://patents.google.com/patent/US3761800A); and *Pulse frequency modulation control for a heater* [US 4,604,517](https://patents.google.com/patent/US4604517), which spreads the integral cycles out uniformly instead of in one burst.
* **Binary rate multipliers.** The TTL [SN7497](https://www.ti.com/product/SN7497) "synchronous 6-bit binary rate multiplier" outputs $M$ evenly spread pulses per 64 clocks by gating counter states with the binary weights of $M$. Its pulse order is not identical to the bit-reversal threshold used here. A simulation over all 6-bit $M$ shows they match for only 8 of 65 values. It has the same guarantee, though: every aligned power-of-two window is within one pulse.
* **Van der Corput sequence (1935).** The bit-reversed counter is the base-2 radical inverse, the classic low-discrepancy sequence. Low discrepancy is why the extra units spread evenly, and why the error over arbitrary windows grows only logarithmically. See, for example, [Discrepancy results for the Van der Corput sequence](https://arxiv.org/abs/1710.01560).
* **Ordered dithering (Bayer, 1973).** In halftoning, Bayer's index matrix orders thresholds recursively. Its one-dimensional analogue is the bit-reversal order used here. See [ordered dithering](https://en.wikipedia.org/wiki/Ordered_dithering).
* **Dithered DACs.** Extending DAC or PWM resolution by alternating between adjacent codes is common in application notes. Most use sequences other than bit reversal.

## Possible extension: halving the switching rate

An earlier write-up of this method, from 2017, also described a **dimer** variant. Alternate blocks are emitted in reverse (off units first, then on units), so the on-time of block pairs joins across the boundary and the output switches about half as often. Each block still delivers $N_1(c)$ units, so the bounds for block-aligned windows are unchanged. ACZCPWM does not implement it. With a zero-cross SSR, switching events are cheap, so the simpler pattern was kept.
