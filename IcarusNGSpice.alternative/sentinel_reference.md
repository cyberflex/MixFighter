# Analog Event Sentinels — Complete Reference

## Current state (v3 design)

Five types exist in the `AnalogEventEntry::Type` enum:

| # | Type | What it detects |
|---|---|---|
| 1 | `THRESHOLD` | V crosses a fixed level (rising / falling / both), with hysteresis |
| 2 | `WINDOW` | V leaves or re-enters the band `[lo, hi]` |
| 3 | `DURATION` | V above/below level for ≥ T_hold **or** ∫V·cond dt ≥ E_threshold |
| 4 | `DERIVATIVE` | `|dV/dt|` exceeds a rate (magnitude only — direction missing) |
| 5 | `PLUGIN` | user `.so` shared library, bool return |

---

## What is missing — systematic audit

### Category 1 — Single-signal level

| Missing | Why needed | Built-in or extension? |
|---|---|---|
| **Glitch** — V crosses level but holds for **less** than T_max | Transient noise / underdamped ringing rejection | Extend `DURATION`: add `glitch_max` field — fires on exit if `t_accum < glitch_max` |
| **Stable** — V stays inside `[lo,hi]` for ≥ T_settle | Settling-time pass/fail (opamp, ADC, PLL) | New type `STABLE` — DURATION logic applied to a window condition instead of a threshold |
| `|V|` > threshold | AC signals around 0V, differential signals | Extend node syntax: `abs(node)` computes `fabs(v)` before evaluation |

### Category 2 — Two-signal arithmetic

The entire category is missing. Common examples:

| Expression | Use case |
|---|---|
| `V(outp) - V(outm) > 0.1` | Differential comparator decision |
| `V(outp) - V(outm)` duration / stable | Hold-time check on differential comparator |
| `V(outp) / V(inp) > 0.95` | Closed-loop gain check |
| `V(vdd) < 1.7` | Supply droop (already coverable by THRESHOLD but worth naming) |

**Design decision:** rather than adding type variants for every combination,
extend the **node field** syntax so any sentinel can take a computed expression:

```
diff(a,b)   → V(a) - V(b)
abs(a)      → |V(a)|
ratio(a,b)  → V(a) / V(b)
sum(a,b)    → V(a) + V(b)
```

This single extension propagates to THRESHOLD, WINDOW, DURATION, STABLE, PERIOD, PEAK, and DELAY
without adding any new types. One node-resolver change covers all differential / ratio cases.

### Category 3 — Rate and shape

| Missing | Why needed | Action |
|---|---|---|
| **Signed derivative** — `dV/dt > +rate` (rising only) or `< -rate` (falling only) | Slew-rate check on a particular edge direction | Extend `DERIVATIVE`: add `edge` field (same enum as `THRESHOLD`) |
| **PEAK / VALLEY** — `dV/dt` changes sign | Local extremum detection: overshoot, ringing, oscillator amplitude | New type `PEAK` — tracks sign of `prev_dvdt`, fires on sign change |

### Category 4 — Sequential / time-domain (two events)

| Missing | Why needed | Action |
|---|---|---|
| **DELAY** — time from event A to event B | Propagation delay measurement — fundamental for timing verification | New type `DELAY` — two-node, two-level state machine, writes `t_B − t_A` to `verilog_time_var` |
| **PERIOD** — time between consecutive crossings on the same node | Frequency measurement, jitter, VCO characterisation | New type `PERIOD` — single node, records crossing timestamps, writes period; fires on each crossing |

### Category 5 — Integrated / statistical

| Missing | Why needed | Action |
|---|---|---|
| **AVERAGE** — rolling mean `(∫V dt)/T` above/below level | DC operating-point drift; duty-cycle measurement | New type `AVERAGE` — ring buffer of `(t, v)` pairs, rolling integral / elapsed window |
| **RMS** — `√(∫V² dt / T)` exceeds threshold | Power / thermal check | Can be implemented as `EXPRESSION` (see below) or `PLUGIN`; low priority for built-in |

### Category 6 — Logical / combination

| Missing | Why needed | Action |
|---|---|---|
| **COMBO** — `event_A AND/OR event_B` | Guard conditions (e.g., only fire on supply droop if output is also switching) | New type `COMBO` — references other sentinel IDs, evaluates logical formula of their current conditions |
| **EXPRESSION** — user arithmetic on any set of nodes | Covers differential, ratio, RMS, absolute value, and anything else | New type `EXPRESSION` — user-supplied infix formula string parsed at startup; variables are `v[sig_map_index]` |

---

## Recommended complete built-in set: 12 types

```
EXISTING (kept, some extended):
  1. THRESHOLD   level crossing + hysteresis         [add: diff/abs/ratio node syntax]
  2. WINDOW      inside/outside [lo, hi]             [add: diff/abs node syntax]
  3. DURATION    time or energy above/below level    [add: glitch_max field]
  4. DERIVATIVE  |dV/dt| or signed dV/dt             [add: edge direction field]
  5. PLUGIN      user .so                            [richer init/eval/cleanup interface]

NEW:
  6. STABLE      inside [lo,hi] for >= T_settle      settling time
  7. PEAK        dV/dt sign change                   extrema detection
  8. DELAY       edge A → edge B timing              propagation delay
  9. PERIOD      crossing to crossing                frequency / jitter
  10. AVERAGE    rolling mean above/below level      DC drift / duty cycle
  11. COMBO      AND/OR of other sentinel IDs        guard conditions
  12. EXPRESSION arithmetic formula on node set      covers everything else
```

---

## OSDI role — clarified

OSDI / OpenVAF compiled models are **not a sentinel type**. They are a **signal source**.

An OSDI model adds computed SPICE nodes (e.g., a running integral, an RMS accumulator,
a behavioural comparator output) to the netlist. Those nodes appear in `sig_map` like
any other node. Any built-in sentinel then monitors them:

```spice
* OSDI model computes running integral of condition:
X_integ  outp  integ_out  duration_integrator  v_thresh=1.62  ic=0
```
```ini
# Bridge monitors the OSDI output node with a simple THRESHOLD:
analog_event_0 = threshold integ_out rising 5e-9   | label=hold_5ns
```

This means: **once the DURATION sentinel exists, OSDI integration models become
unnecessary for that case** — the C++ accumulator inside DURATION does the same job.
OSDI is most valuable for physics-accurate models (nonlinear settling, thermal effects)
that the bridge's linear accumulator cannot capture.

---

## PLUGIN — richer interface needed

The current design passes only `void* userdata` with no standard format.
A plugin implementing DELAY or PERIOD needs configuration parameters (levels, node names).
The richer interface:

```c
// In a public header: analog_event_plugin.h
// Thread context: all functions called on NGSpice thread, under state.lock.

typedef struct {
    // Called once at cbStartOfSimulation.
    // params: the attribute string from the cfg line after "plugin path::sym"
    //   e.g.  "node_a=outp node_b=outm level_a=0.9 level_b=0.9"
    // sig_names / n_sigs: the sig_map at that point (may still be empty — use lazily)
    // Returns: plugin state pointer (passed to eval and cleanup)
    void* (*init)(const char* params,
                  const char* const* sig_names, int n_sigs);

    // Called every ng_send_data, same as current bool eval.
    // ud:      state pointer from init()
    // msg:     256-byte buffer for a human-readable fire message
    // Returns: true = fire the event
    bool  (*eval)(double t_spice,
                  const double* voltages, int n_vecs,
                  void* ud, char* msg);

    // Called at end of simulation. Free any resources.
    void  (*cleanup)(void* ud);

} AnalogEventPlugin;

// The .so must export a symbol of this name:
// extern "C" AnalogEventPlugin analog_event_plugin_v1;
```

```ini
# cfg syntax:
analog_event_7 = plugin ./libmycheck.so::my_checker  node_a=outp node_b=outm level=0.9
#                                                     ↑ this whole tail becomes "params"
```

The bridge `dlsym`s `analog_event_plugin_v1` from the `.so`, calls `init` at startup
with everything after the `::symbol` token as the `params` string, and calls
`eval` / `cleanup` at the appropriate times.

---

## Complete cfg syntax reference (updated)

```ini
# ─── Single-node level ──────────────────────────────────────────────────────

# Level crossing (rising / falling / both), optional hysteresis
analog_event_0 = threshold outp rising 1.2           | hysteresis=0.05

# Differential crossing (V(outp)-V(outm) > 0.1 V, rising)
analog_event_1 = threshold diff(outp,outm) rising 0.1

# Absolute value (|V(outp)| > 0.9 V)
analog_event_2 = threshold abs(outp) rising 0.9

# ─── Duration / energy ──────────────────────────────────────────────────────

# Time above level (the primary default sentinel):
analog_event_3 = duration outp above 0.9*vref for 5ns
analog_event_4 = duration outp below 0.1*vref for 2ns

# Energy: ∫ V·condition dt > threshold (V·s):
analog_event_5 = duration outp above 0.9*vref energy 4.5e-9

# Glitch: crossed threshold but held for LESS than T_max (noise rejection):
analog_event_6 = duration outp above 0.9*vref glitch 500ps
#   fires when: signal rose above threshold AND fell back within 500 ps

# ─── Window ─────────────────────────────────────────────────────────────────

# Exit from [lo, hi]:
analog_event_7 = window outp 0.15 1.65

# Differential window (lo < V(a)-V(b) < hi):
analog_event_8 = window diff(outp,outm) -0.1 0.1

# ─── Stable (settling time) ─────────────────────────────────────────────────

# V stays within [lo, hi] for >= T_settle:
analog_event_9 = stable outp 0.85 0.95 for 10ns      | label=outp_settled

# Differential stable:
analog_event_10 = stable diff(outp,outm) -0.01 0.01 for 5ns

# ─── Derivative / rate ──────────────────────────────────────────────────────

# Magnitude: |dV/dt| > 1 GV/s
analog_event_11 = derivative outp 1e9

# Signed (rising slew rate only):
analog_event_12 = derivative outp rising 1e9

# Signed (falling):
analog_event_13 = derivative outp falling 2e9

# ─── Peak / Valley / Extremum ───────────────────────────────────────────────

# Fires at any local extremum (dV/dt sign change):
analog_event_14 = peak outp

# Only at local maxima:
analog_event_15 = peak outp max

# Only at local minima:
analog_event_16 = peak outp min

# ─── Propagation delay ──────────────────────────────────────────────────────

# Time from V(inp) rising through 0.5*vref to V(outp) rising through 0.9*vref:
analog_event_17 = delay from inp rising 0.5*vref to outp rising 0.9*vref
#   writes delay (seconds) to verilog_time_var; fires on every complete A→B pair.

# ─── Period / frequency ─────────────────────────────────────────────────────

# Time between consecutive rising crossings through 0.9*vref:
analog_event_18 = period outp rising 0.9*vref
#   writes period (seconds) to verilog_time_var on each cycle.

# ─── Rolling average ────────────────────────────────────────────────────────

# Mean of V(outp) over the last 10 ns drops below 0.9 V:
analog_event_19 = average outp below 0.9 over 10ns

# ─── Combination (logical) ──────────────────────────────────────────────────

# Fire only when both event_7 AND event_9 are currently active:
analog_event_20 = combo event_7 AND event_9

# Either condition:
analog_event_21 = combo event_3 OR event_4

# ─── Expression (arbitrary formula) ─────────────────────────────────────────

# Gain check: V(outp)/V(inp) drops below 0.9:
analog_event_22 = expression ratio(outp,inp) < 0.9

# RMS of outp over 10ns window falls below threshold:
analog_event_23 = expression rms(outp,10ns) < 0.5*vref

# ─── Plugin (user .so) ──────────────────────────────────────────────────────

# Simple (original interface):
analog_event_24 = plugin ./libcheck.so::my_sentinel

# With parameters (new interface, everything after :: symbol becomes params):
analog_event_25 = plugin ./libcheck.so::sar_glitch_check  node=outp level=0.9*vref window=5ns

# ─── Shared attributes (any sentinel) ───────────────────────────────────────
# label=NAME          human-readable name in log
# inject=yes|no       register cbAfterDelay (default yes)
# expose=yes|no       call update_exposed_reals at T_event (default yes)
# alter=SRC,V         ngSpice_Command("alter SRC dc=V") at T_event
# time_var=HIER.PATH  write T_event (seconds) into Verilog `real`
# id_var=HIER.PATH    write event N into Verilog `integer`
# reset=yes|no        (duration, stable, average) reset state on condition exit
```

---

## Node expression syntax

Applies uniformly to all sentinel types for the monitored node field.

| Syntax | Value computed | Example use |
|---|---|---|
| `outp` | `V(outp)` directly from sig_map | standard single-ended |
| `diff(a,b)` | `V(a) − V(b)` | differential comparator, DAC |
| `abs(a)` | `|V(a)|` | AC signal around 0 |
| `sum(a,b)` | `V(a) + V(b)` | common-mode check |
| `ratio(a,b)` | `V(a) / V(b)` (guard: b≠0) | closed-loop gain |
| `rms(a,T)` | `√(∫V²dt / T)` rolling window | power check |
| `a#branch` | branch current from sig_map | supply current |

---

## Implementation classification

### Complexity tiers

| Type | State fields | Nodes | Implementation difficulty |
|---|---|---|---|
| `THRESHOLD` | `prev_value`, `armed` | 1 | ★ already done |
| `WINDOW` | `in_window` | 1 | ★ already done |
| `DURATION` | `accum_time`, `accum_energy`, `prev_t`, `prev_v` | 1 | ★ already done |
| `DERIVATIVE` | `prev_v`, `prev_t` | 1 | ★ already done |
| `STABLE` | `accum_time`, `prev_t` | 1 (or expr) | ★★ minor new type |
| `PEAK` | `prev_dvdt_sign`, `prev_v`, `prev_t` | 1 | ★★ minor new type |
| `PERIOD` | `last_crossing_t`, `prev_v` | 1 | ★★ minor new type |
| `AVERAGE` | `ring_buf[]`, `ring_sum`, `ring_head` | 1 | ★★★ ring buffer |
| `DELAY` | `first_crossing_t`, `waiting_for_b`, `prev_v_a`, `prev_v_b` | 2 | ★★★ two-node SM |
| `COMBO` | references to other entries | N | ★★★ meta-sentinel, eval order matters |
| `EXPRESSION` | depends on formula | N | ★★★★ formula parser / JIT |
| `PLUGIN` | opaque `void*` | any | ★ interface only |

### Suggested implementation order

**Phase 1 — Extend existing types** (low effort, high value):
- Add `edge` direction to `DERIVATIVE` (rising / falling / both)
- Add `glitch_max` to `DURATION` (fires on condition *exit* if `t_accum < glitch_max`)
- Add `diff(a,b)`, `abs(a)` node resolution
- Richer `PLUGIN` interface (`init` / `eval` / `cleanup`)

**Phase 2 — Simple new types** (each ≈ 30–60 lines of new code):
- `STABLE` (DURATION logic, window condition instead of threshold)
- `PEAK` (derivative sign tracking)
- `PERIOD` (crossing timestamp)

**Phase 3 — Multi-node / stateful**:
- `DELAY` (two-node state machine)
- `AVERAGE` (ring buffer)

**Phase 4 — Meta / complex**:
- `COMBO` (requires careful ordering: other sentinels must be evaluated first)
- `EXPRESSION` (formula parser; consider using `tinyexpr` or similar)

---

## OSDI integration pattern (reference)

An OSDI model is instantiated in the SPICE netlist and produces output nodes that
the bridge monitors via the normal `sig_map`. The sentinel does not know or care
that its input came from an OSDI model vs a plain B-source vs a physical transistor.

```spice
* Netlist: OSDI model computes ∫[V(outp)>1.62] dt as a voltage (C=1F integrator)
.pre_osdi duration_sentinel.osdi
X_dur0  outp  dur0_out  dur_sentinel  v_thresh=1.62  ic=0
```

```ini
# Bridge monitors the OSDI output node with THRESHOLD:
# (DURATION built-in is simpler for most cases; OSDI adds physics accuracy)
analog_event_0 = threshold dur0_out rising 5e-9   | label=hold_5ns_osdi
```

The `duration_sentinel.osdi` model implements (in Verilog-AMS):
```verilog
module dur_sentinel(in, out);
  input  in;  electrical in;
  output out; electrical out;
  parameter real v_thresh = 0.9;
  parameter real ic       = 0.0;
  analog
    V(out) <+ idt( V(in) > v_thresh ? 1.0 : 0.0, ic );
endmodule
```

This gives SPICE-solver-accurate integration (adaptive step, proper interpolation),
at the cost of needing OpenVAF to compile and `.pre_osdi` in the netlist.
The bridge's built-in `DURATION` C++ accumulator is preferred for most use cases.
