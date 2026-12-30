# Suggested Improvements

Proposals, not yet implemented.

## 1. Swing weight estimate that uses mass (parallel-axis form)

**Status:** suggested 2026-10-25, not implemented.

### Problem

`estimate_MOI()` returns `BP(mm) / 2.08`. It ignores mass: two paddles with the same
balance point get the same ESW at 210 g and at 240 g. At a fixed shape and balance
point, swing weight is proportional to mass, so that pair really differs by about 14%.

### What the scale can measure

With two fixed supports (handle at 2.0 in, head at 13.0 in) and the butt stop, the
readings give exactly two quantities:

- mass `M = head + handle`
- balance point `x = (2*handle + 13*head) / M` (inches from the butt)

Swing weight is the moment of inertia about a pivot `p` (conventionally 10 cm from
the butt). By the parallel-axis theorem:

```
I_p = M * (x - p)^2  +  M * k^2
```

`k` is the radius of gyration about the balance point. The first term is exact from
the readings. The second can't be measured by a static scale: any mass distribution
with the same `M` and `x` gives the same two load-cell readings. For example, tape at
the tip balanced by a counterweight in the handle raises swing weight without moving
the balance point.

### Proposal

Replace the BP-only formula with the parallel-axis form, with `k` as a fitted constant:

```cpp
// Sketch only: not implemented.
const float PIVOT_CM = 10.0f;   // swing weight pivot, from the butt
const float K_HAT_CM = ...;     // fitted radius of gyration about the balance point

float estimate_MOI() {          // kg*cm^2
  float m_kg = (lastVal1 + lastVal2) / 1000.0f;   // lastVal1/2 are grams
  float d_cm = calculate_BP() * 2.54f - PIVOT_CM;
  return m_kg * (d_cm * d_cm + K_HAT_CM * K_HAT_CM);
}
```

- The result is in kg·cm², the unit swing-weight machines report. The scale changes
  from today's ESW numbers, so the display label and any NFC field that stores ESW
  need to change with it.
- `K_HAT_CM` should be fitted to true swing weights measured on reference paddles
  (pendulum or swing-weight machine) across shapes, weights and lead-tape layouts. The
  spread left after the fit is the estimate's uncertainty. Until reference data
  exists, `K_HAT_CM` could be chosen so the new formula matches today's ESW for a
  typical paddle, but that only gives continuity, not accuracy.
- It stays an estimate. It fixes the mass blindness but still can't tell a widebody
  paddle from an elongated one with the same mass and balance point.

### Related

- The `(x - p)^2` term makes balance-point error matter more. The effective support
  positions could be calibrated with a reference bar of known mass and balance point
  rather than assumed to be 2.0 in and 13.0 in.
- A true measurement needs a pendulum period: `I_p = M*g*d*T^2 / (4*pi^2)` with
  `d = x - p`, using the mass and balance point the scale already reads. Those
  measurements are also what `K_HAT_CM` would be fitted against.
- USAP PI Properties Test Plan Rev 1.8 records mass and balance point only. Swing
  weight was left out because the current ESW ignores mass.
