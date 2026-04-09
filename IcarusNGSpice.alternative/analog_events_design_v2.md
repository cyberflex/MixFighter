# Analog Event System — Architecture & Implementation Design v2

## Clarifications from review

Three key corrections versus v1:

**1. Icarus cannot be unblocked if nobody is waiting on the semaphore.**
The `cbAfterDelay` trick ("Icarus stops at 5.001ns if you register a callback there")
only works when Icarus is *free-running* in its event loop, not when it is blocked on
`pipesem_wait`. If `ensure_spice_sync` puts Icarus to sleep, a `cbAfterDelay` registered
before the sleep fires only after Icarus unblocks — which may be too late.
→ The blocking model must be preserved; the lookahead target must be set *before* blocking.

**2. The adaptive lookahead solves the config problem.**
`vpiNextSimTime` is not reliably supported by Icarus. But from inside any
`calltf`/`cbValueChange` callback the bridge already knows `T_now`. It also records
`T_prev` (the previous `ensure_spice_sync` call time). The inter-event interval
`Δ = T_now − T_prev` is the *observed* digital clock period at this point in simulation.
Using `Δ` as the SPICE lookahead window is self-calibrating — no user config needed.
First call uses a safe default (one SPICE timestep × some multiplier).

**3. The cbAfterDelay role is injection-only, not discovery.**
`cbAfterDelay` is used *after* the analog event has been detected and SPICE has already
been paused. At that point Icarus is still at `T_now` (blocked, then just unblocked).
`T_event > T_now`, so `cbAfterDelay(T_event − T_now)` is always a positive delay —
always valid. Its job is to make Icarus's event loop fire a real VPI callback *at*
`T_event` so the testbench sees updated Verilog signals at the correct simulation time.

---

## Execution model

```
╔══════════════════════════════════════════════════════════════════════╗
║  ICARUS THREAD                     NGSPICE THREAD                   ║
╠══════════════════════════════════════════════════════════════════════╣
║                                                                      ║
║  $spice_sync at T_now:                                               ║
║    Δ = T_now − T_prev_handshake                                      ║
║    t_icarus_target = T_now + Δ  ← lookahead                         ║
║    (reset fired_this_window on all sentinels)                        ║
║    block on sem_analog_done ────────────────────────────────────┐    ║
║                                                                  │    ║
║                                    ng_send_data called at each   │    ║
║                                    SPICE timestep T_s:           │    ║
║                                      fill analog_voltages[]      │    ║
║                                      evaluate_sentinels(T_s)     │    ║
║                                        if sentinel fires:        │    ║
║                                          t_icarus_target = T_s  │    ║
║                                          (gate now trips)        │    ║
║                                      gate check:                 │    ║
║                                        T_s < t_target → return 0 │   ║
║                                        T_s >= t_target:          │    ║
║                                          disarm (→ DBL_MAX)      │    ║
║                                          post sem_analog_done ───┘    ║
║                                          wait sem_digital_done ──┐    ║
║                                                                   │    ║
║  unblocked — still at VPI time T_now:                            │    ║
║    check analog_event_pending?                                    │    ║
║                                                                   │    ║
║    ── NO EVENT (normal, SPICE reached T_now+Δ): ──               │    ║
║      update_exposed_reals()                                       │    ║
║      flush_dac_alters()                                           │    ║
║      post sem_digital_done ──────────────────────────────────────┘    ║
║      return from ensure_spice_sync                               │    ║
║                                                                   │    ║
║    ── ANALOG EVENT (SPICE stopped at T_event < T_now+Δ): ──      │    ║
║      run alter actions for this event                             │    ║
║      update_exposed_reals()  ← snapshot at T_event               │    ║
║      flush_dac_alters()                                           │    ║
║      post sem_digital_done ──────────────────────────────────────┘    ║
║      register cbAfterDelay(T_event − T_now) [always > 0]         │    ║
║      return from ensure_spice_sync                                │    ║
║                                                                   │    ║
║                                    SPICE resumes from T_event ───┘    ║
║                                                                        ║
║  Icarus event loop runs from T_now toward T_now+Δ                     ║
║  cbAfterDelay fires at T_event:                                        ║
║    on_analog_event_inject():                                           ║
║      Verilog reals already injected (done above, frozen snapshot)      ║
║      write event time to verilog_time_var if configured                ║
║      write event id to verilog_event_id_var if configured              ║
║      testbench reacts to value changes via normal always @             ║
║                                                                        ║
╚══════════════════════════════════════════════════════════════════════╝
```

---

## Adaptive lookahead — no config needed

```cpp
// Inside ensure_spice_sync, before blocking:

double Δ = t_now - state.last_handshake_icarus_time;

// First call: Δ == t_now (since last_handshake starts at 0).
// Use the SPICE timestep as a safe default for first call only.
if (Δ < state.spice_min_dt * 2.0)
    Δ = state.spice_min_dt * 10.0;  // safe initial window

// Arm gate to T_now + Δ (not T_now as before)
double t_target = t_now + Δ;
// But never beyond shutting_down or beyond SPICE sim end:
state.t_icarus_target  = t_target;
state.gate_master_time = t_now;

// Reset per-window dedup state:
for (auto &ae : cfg.analog_events)
    ae.fired_this_window = false;
```

`state.spice_min_dt` is set in `ng_send_data` on the first two consecutive calls:

```cpp
// In ng_send_data, after reading sim_time_analog:
static double prev_spice_t = -1.0;
if (prev_spice_t >= 0.0 && state.spice_min_dt <= 0.0) {
    double dt = state.sim_time_analog - prev_spice_t;
    if (dt > 0.0) state.spice_min_dt = dt;
}
prev_spice_t = state.sim_time_analog;
```

This makes the lookahead window self-calibrate to exactly one inter-event digital
interval, and adapts automatically if the clock frequency changes mid-simulation.

---

## Duration / energy sentinel — the most important one

### Why it matters

A simple threshold crossing fires the instant the signal crosses a level.
But physical devices react to *time above threshold* (glitch filters, hold times)
or *energy delivered* (capacitor charge, thermal dissipation).
The correct sentinel for these is:

```
"V(node) > 0.9×Vref has been true for at least T_hold"
```

or the energy variant:

```
"∫ V(node) dt  over the window > E_threshold"
```

### Three implementation strategies

#### Strategy 1 — Pure C++ accumulator (simplest, no SPICE model change)

Runs entirely inside `evaluate_sentinels()` on the NGSpice thread.
Uses the SPICE timestep `dt` from consecutive `ng_send_data` calls as the integration step.
Variable-step SPICE means `dt` varies — this naturally follows the SPICE integrator's
own accuracy, so no additional error is introduced.

```
DURATION sentinel state per entry:
  double accum_time;      // ∫ condition dt  accumulated this window
  double accum_energy;    // ∫ V·condition dt accumulated this window (optional)
  double prev_t;          // T of previous ng_send_data call
  bool   above;           // was condition true at prev step?

Each ng_send_data call:
  dt = t_spice - prev_t
  condition = (V > 0.9*Vref) or (V < 0.1*Vref) [or user expression]
  if (condition):
      accum_time   += dt
      accum_energy += V * dt
  else:
      if reset_on_exit: accum_time = accum_energy = 0  [optional]
  
  fire = (accum_time >= T_hold) || (accum_energy >= E_threshold)
```

**Pros:** Zero netlist changes, works with any existing SPICE file.  
**Cons:** Accuracy bounded by SPICE output step (not internal integration step).
For very short hold times (< SPICE output step) this can miss events.

#### Strategy 2 — B-source + capacitor integrator in SPICE (best accuracy)

The SPICE integrator itself computes `∫ condition dt` with full adaptive step accuracy.
No extra `ng_send_data` arithmetic needed — the sentinel just monitors a SPICE node.

Generated netlist fragment (can be auto-appended by bridge at startup):

```spice
* ── Auto-generated duration sentinel for node "outp", Vref=1.8 ──
* B_cond: outputs 1.0 when condition met, 0.0 otherwise
B_cond_0  cond_0  0  V = if( V(outp) > 0.9*1.8, 1.0, 0.0 )

* I_integ drives C_integ: dV/dt = I/C = condition/1 → V(integ_0) = ∫ condition dt
* (C=1 Farad → V(integ_0) has units of seconds — directly comparable to T_hold)
* IC=0: integrator starts at zero each conversion
I_integ_0  integ_0  0  CURRENT = V(cond_0)
C_integ_0  integ_0  0  1.0  IC=0

* Bridge monitors V(integ_0) via expose_analog or direct sig_map lookup.
* Fires when V(integ_0) >= T_hold_seconds.
```

The sentinel in `evaluate_sentinels()` then just does:

```cpp
// DURATION_SPICE type: spice_idx points to integ_0 node
double integral_t = state.analog_voltages[ae.spice_idx];
fires = (integral_t >= ae.duration_hold);
```

The SPICE integrator's variable-step algorithm handles the accuracy automatically.
The bridge auto-generates and appends this netlist fragment at startup based on
`analog_event_N` cfg entries of type `duration`.

**Pros:** Full SPICE accuracy. Integrator resets correctly with IC=0 on `uic`.  
**Cons:** Adds nodes to SPICE netlist; C=1 Farad is physically unreasonable but harmless
for behavioral simulation.

**ngspice `idt()` alternative:** ngspice supports `idt()` inside B-sources in recent
versions (via the `ngspice` SPICE extensions or `pre_osdi` SPICE functions):

```spice
B_integ_0  integ_0  0  V = idt( if(V(outp)>0.9*1.8, 1.0, 0.0), 0 )
```

This is cleaner if your ngspice build supports it. The bridge can probe at startup
and use `idt()` if available, falling back to I+C otherwise.

#### Strategy 3 — OpenVAF / OSDI compiled model

For users who want a reusable, parameterized model. Write in Verilog-AMS:

```verilog
// File: duration_sentinel.vams
`include "disciplines.vams"
module duration_sentinel(in, accum);
  input  in;      electrical in;
  output accum;   electrical accum;
  parameter real  v_threshold = 0.9 * 1.8;
  parameter real  reset_val   = 0.0;
  real cond;
  analog begin
    cond = (V(in) > v_threshold) ? 1.0 : 0.0;
    V(accum) <+ idt(cond, reset_val);
  end
endmodule
```

Compile with OpenVAF → `.osdi` → load with `pre_osdi` in netlist `.control`.
Instantiate once per sentinel. Bridge monitors the `accum` node via `sig_map`.

**Pros:** Clean, reusable, parameterized. Works with ngspice + OpenVAF out of the box.  
**Cons:** Requires OpenVAF toolchain; not portable to other SPICE engines without recompile.

### Recommended default

Use **Strategy 1 (C++ accumulator)** as the always-available default.
Offer **Strategy 2 (B-source + C)** as an opt-in via cfg flag:
```ini
analog_event_0 = duration outp above 0.9*vref for 5ns   | spice_integrator=yes
```

---

## Data structures

### `AnalogEventEntry`

```cpp
struct AnalogEventEntry {
    int         id;             // N in analog_event_N
    std::string label;          // optional, for log messages

    enum class Type {
        THRESHOLD,              // V crosses a level
        WINDOW,                 // V leaves [lo, hi]
        DURATION,               // V above/below threshold for >= T_hold (or energy)
        DERIVATIVE,             // |dV/dt| exceeds rate
        PLUGIN,                 // user .so function
    } type;

    // ── Common: which SPICE node ──────────────────────────────────────────
    std::string spice_name;     // e.g. "outp"
    int         spice_idx = -1; // resolved at ng_send_init_data time

    // ── THRESHOLD ─────────────────────────────────────────────────────────
    double      threshold  = 0.0;
    enum class Edge { RISING, FALLING, BOTH } edge = Edge::BOTH;
    double      hysteresis = 0.0;
    double      prev_value = 0.0;  // updated every step
    bool        armed      = true; // false while waiting for hysteresis recovery

    // ── WINDOW ────────────────────────────────────────────────────────────
    double      win_lo = 0.0, win_hi = 1.8;
    bool        in_window = true;  // set on first ng_send_data call

    // ── DURATION ──────────────────────────────────────────────────────────
    // Condition: V(node) > level (above=true) or < level (above=false)
    double      dur_level  = 0.0;  // e.g. 0.9 * vref
    bool        dur_above  = true; // true = fire when time_above >= hold
    double      dur_hold   = 0.0;  // seconds; OR use energy_threshold
    double      dur_energy = 0.0;  // V·s; 0 = use time only
    bool        dur_reset_on_exit = true; // reset accumulator when condition false
    // C++ accumulator state:
    double      dur_accum_time   = 0.0;
    double      dur_accum_energy = 0.0;
    double      dur_prev_t       = -1.0;
    // SPICE integrator mode (Strategy 2):
    bool        dur_use_spice_integ = false;
    std::string dur_integ_node;     // SPICE node name for the integral
    int         dur_integ_idx = -1; // sig_map index for that node

    // ── DERIVATIVE ────────────────────────────────────────────────────────
    double      deriv_threshold = 0.0;   // V/s
    double      deriv_prev_v    = 0.0;
    double      deriv_prev_t    = -1.0;

    // ── PLUGIN ────────────────────────────────────────────────────────────
    // bool fn(double t, const double* v, int n, void* ud, char* msg_out_256)
    typedef bool (*PluginFn)(double, const double*, int, void*, char*);
    PluginFn    plugin_fn  = nullptr;
    void*       plugin_ud  = nullptr;
    std::string plugin_so;
    std::string plugin_sym;

    // ── Actions when fired ────────────────────────────────────────────────
    bool        do_inject  = true;  // register cbAfterDelay into Icarus
    bool        do_expose  = true;  // call update_exposed_reals() at event time
    struct AlterAction { std::string source; double value; };
    std::vector<AlterAction> alters;  // immediate ngSpice_Command("alter") on NGSpice thread
    std::string verilog_time_var;     // write T_event (s) into this Verilog `real`
    vpiHandle   verilog_time_h = nullptr;
    std::string verilog_id_var;       // write event id into this Verilog `integer`
    vpiHandle   verilog_id_h   = nullptr;

    // ── Per-window dedup ──────────────────────────────────────────────────
    bool        fired_this_window = false;
};
```

### `SharedState` additions

```cpp
// ── Adaptive lookahead ─────────────────────────────────────────────────────
double          spice_min_dt;        // observed minimum SPICE output step (seconds)

// ── Analog event injection ─────────────────────────────────────────────────
volatile int    analog_event_pending;   // 1 = sentinel fired, awaiting cbAfterDelay
double          analog_event_time;      // SPICE time at which sentinel fired
int             analog_event_id;        // index into cfg.analog_events[]
char            analog_event_msg[256];  // log / plugin message
```

### `BridgeConfig` additions

```cpp
std::vector<AnalogEventEntry> analog_events;
```

---

## cfg syntax

```ini
# ── Duration sentinels (recommended defaults) ─────────────────────────────

# "outp has been above 0.9*vref for at least 5 ns"
analog_event_0 = duration outp above 0.9*vref for 5ns

# "outp has been below 0.1*vref for at least 2 ns"
analog_event_1 = duration outp below 0.1*vref for 2ns

# Energy (volt-seconds): ∫V dt > threshold while V > level
analog_event_2 = duration outp above 0.9*vref energy 4.5e-9   | label=MSB_hold

# With SPICE integrator for maximum accuracy:
analog_event_3 = duration dac_p above 0.9*vref for 3ns   | spice_integrator=yes

# ── Other sentinels ───────────────────────────────────────────────────────

# Rising threshold with hysteresis
analog_event_4 = threshold outp rising 1.2              | hysteresis=0.05

# Window exit
analog_event_5 = window outp 0.15 1.65

# Rate of change
analog_event_6 = derivative outp > 1e9

# User plugin
analog_event_7 = plugin ./my_events.so::check_sar_glitch

# ── Actions (appended after |, any order) ────────────────────────────────
# inject         → schedule cbAfterDelay into Icarus (default yes)
# expose         → call update_exposed_reals at T_event (default yes)
# alter=SRC,V    → ngSpice_Command("alter SRC dc=V") immediately
# time_var=PATH  → write T_event (seconds) into Verilog real at PATH
# id_var=PATH    → write event N into Verilog integer at PATH
# label=NAME     → human-readable label for log output
# hysteresis=V   → (threshold only) re-arm deadband
# spice_integrator=yes → use B+C integrator netlist for duration sentinel
# reset=yes|no   → (duration) reset accumulator when condition exits (default yes)
```

---

## `evaluate_sentinels()` — the hot path

Called from `ng_send_data`, under `state.lock`, on the NGSpice thread.
Returns on the **first** event that fires (lowest `id` wins).
Later events in the same window are deduped by `fired_this_window`.

```cpp
static void evaluate_sentinels(double t_spice) {
    if (state.analog_event_pending) return;  // already have one queued

    char msg[256];
    for (auto &ae : cfg.analog_events) {
        if (ae.fired_this_window) continue;
        if (ae.spice_idx < 0 && ae.type != AnalogEventEntry::Type::PLUGIN) continue;

        double v   = (ae.spice_idx >= 0) ? state.analog_voltages[ae.spice_idx] : 0.0;
        bool fires = false;
        msg[0]     = '\0';

        switch (ae.type) {

        case AnalogEventEntry::Type::THRESHOLD: {
            bool cross = false;
            if (ae.edge == AnalogEventEntry::Edge::RISING  || ae.edge == AnalogEventEntry::Edge::BOTH)
                cross |= (ae.prev_value < ae.threshold) && (v >= ae.threshold);
            if (ae.edge == AnalogEventEntry::Edge::FALLING || ae.edge == AnalogEventEntry::Edge::BOTH)
                cross |= (ae.prev_value > ae.threshold) && (v <= ae.threshold);

            if (cross && ae.armed) {
                fires    = true;
                ae.armed = false;
                snprintf(msg, sizeof(msg), "threshold[%d] '%s' crossed %.4g V (%.4g→%.4g)",
                         ae.id, ae.spice_name.c_str(), ae.threshold, ae.prev_value, v);
            }
            // Hysteresis re-arm:
            if (!ae.armed) {
                bool recover = (ae.edge == AnalogEventEntry::Edge::RISING  && v < ae.threshold - ae.hysteresis)
                            || (ae.edge == AnalogEventEntry::Edge::FALLING && v > ae.threshold + ae.hysteresis)
                            || (ae.edge == AnalogEventEntry::Edge::BOTH    &&
                                (v < ae.threshold - ae.hysteresis || v > ae.threshold + ae.hysteresis));
                if (recover) ae.armed = true;
            }
            ae.prev_value = v;
            break;
        }

        case AnalogEventEntry::Type::WINDOW: {
            bool now_in = (v >= ae.win_lo && v <= ae.win_hi);
            if (ae.in_window != now_in) {
                fires = true;
                snprintf(msg, sizeof(msg), "window[%d] '%s' %s [%.4g,%.4g] at %.4g V",
                         ae.id, ae.spice_name.c_str(),
                         now_in ? "re-entered" : "exited",
                         ae.win_lo, ae.win_hi, v);
            }
            ae.in_window = now_in;
            break;
        }

        case AnalogEventEntry::Type::DURATION: {
            // ── SPICE integrator path ─────────────────────────────────────
            if (ae.dur_use_spice_integ && ae.dur_integ_idx >= 0) {
                double integ_v = state.analog_voltages[ae.dur_integ_idx];
                if (ae.dur_energy > 0.0) {
                    // integ node holds ∫ V·condition dt — need separate energy node
                    // (TODO: extend for energy; for now treat integ as time integral)
                }
                fires = (integ_v >= ae.dur_hold);
                if (fires)
                    snprintf(msg, sizeof(msg),
                             "duration[%d] '%s' SPICE-integ %.4g s >= hold %.4g s",
                             ae.id, ae.spice_name.c_str(), integ_v, ae.dur_hold);
                break;
            }
            // ── C++ accumulator path ──────────────────────────────────────
            if (ae.dur_prev_t >= 0.0) {
                double dt  = t_spice - ae.dur_prev_t;
                bool   cond = ae.dur_above ? (v > ae.dur_level) : (v < ae.dur_level);
                if (cond) {
                    ae.dur_accum_time   += dt;
                    ae.dur_accum_energy += v * dt;
                } else if (ae.dur_reset_on_exit) {
                    ae.dur_accum_time   = 0.0;
                    ae.dur_accum_energy = 0.0;
                }
                bool time_fire   = (ae.dur_hold   > 0.0 && ae.dur_accum_time   >= ae.dur_hold);
                bool energy_fire = (ae.dur_energy  > 0.0 && ae.dur_accum_energy >= ae.dur_energy);
                fires = time_fire || energy_fire;
                if (fires)
                    snprintf(msg, sizeof(msg),
                             "duration[%d] '%s' %s %.4g V: t_accum=%.4g s (hold=%.4g s)"
                             "  E_accum=%.4g V·s (E_thr=%.4g V·s)",
                             ae.id, ae.spice_name.c_str(),
                             ae.dur_above ? "above" : "below", ae.dur_level,
                             ae.dur_accum_time, ae.dur_hold,
                             ae.dur_accum_energy, ae.dur_energy);
            }
            ae.dur_prev_t = t_spice;
            break;
        }

        case AnalogEventEntry::Type::DERIVATIVE: {
            if (ae.deriv_prev_t >= 0.0) {
                double dt = t_spice - ae.deriv_prev_t;
                if (dt > 1e-25) {
                    double dvdt = (v - ae.deriv_prev_v) / dt;
                    if (std::abs(dvdt) > ae.deriv_threshold) {
                        fires = true;
                        snprintf(msg, sizeof(msg),
                                 "derivative[%d] '%s' dV/dt=%.4g V/s (thr=%.4g V/s)",
                                 ae.id, ae.spice_name.c_str(), dvdt, ae.deriv_threshold);
                    }
                }
            }
            ae.deriv_prev_v = v;
            ae.deriv_prev_t = t_spice;
            break;
        }

        case AnalogEventEntry::Type::PLUGIN:
            if (ae.plugin_fn)
                fires = ae.plugin_fn(t_spice, state.analog_voltages,
                                     (int)sig_map.names.size(), ae.plugin_ud, msg);
            break;
        }

        if (!fires) continue;
        ae.fired_this_window = true;

        // ── Record event for Icarus injection ────────────────────────────
        // ngSpice_Command for alters must run AFTER mutex unlock — collect here,
        // call in the caller (ng_send_data) just before the gate check.
        // Store the alter list in a thread-local staging area:
        state.analog_event_pending = 1;
        state.analog_event_time    = t_spice;
        state.analog_event_id      = ae.id;
        strncpy(state.analog_event_msg, msg, 255);
        state.analog_event_msg[255] = '\0';

        // Override gate to trip immediately at this SPICE timestep:
        if (t_spice < state.t_icarus_target)
            state.t_icarus_target = t_spice;

        INFO("[sentinel] FIRED: %s  t=%.6g ns → Icarus injection pending",
             msg, t_spice * 1e9);
        return;  // first event wins; others deduped next window
    }
}
```

### Calling it from `ng_send_data`

In `ng_send_data`, immediately after the `analog_voltages[]` fill loop and before
`pthread_mutex_unlock`:

```cpp
// Measure minimum SPICE output step (for adaptive lookahead):
{
    static double s_prev_t = -1.0;
    if (s_prev_t >= 0.0 && state.spice_min_dt <= 0.0) {
        double dt = state.sim_time_analog - s_prev_t;
        if (dt > 0.0) state.spice_min_dt = dt;
    }
    s_prev_t = state.sim_time_analog;
}

// Evaluate sentinels (under mutex, NGSpice thread):
if (!cfg.analog_events.empty() && sig_map.ready && !state.analog_event_pending) {
    evaluate_sentinels(state.sim_time_analog);
}

pthread_mutex_unlock(&state.lock);
// (gate check and handshake follow unchanged)
```

After `pthread_mutex_unlock` but *before* the gate check, issue any alter commands
that the fired sentinel requested (these require `ngSpice_Command`, which must be
called without holding the mutex):

```cpp
if (state.analog_event_pending) {
    int ev_id = state.analog_event_id;
    if (ev_id >= 0 && ev_id < (int)cfg.analog_events.size()) {
        for (auto &alt : cfg.analog_events[ev_id].alters) {
            char cmd[128];
            snprintf(cmd, sizeof(cmd), "alter %s dc=%g",
                     alt.source.c_str(), alt.value);
            ngSpice_Command(cmd);
        }
    }
}
```

---

## `ensure_spice_sync` — modified section

Replace the existing "arm gate and block" section:

```cpp
// ── Adaptive lookahead ────────────────────────────────────────────────────
double Δ = t_now - state.last_handshake_icarus_time;
if (Δ < state.spice_min_dt * 2.0 || state.last_handshake_icarus_time == 0.0) {
    // First call or very small step: use 10× observed SPICE output step as window.
    // If spice_min_dt not yet known, use 1 ns as a safe initial guess.
    double fallback = (state.spice_min_dt > 0.0) ? state.spice_min_dt * 10.0 : 1e-9;
    Δ = fallback;
}
double t_target = t_now + Δ;

// Reset per-window dedup for all sentinels:
for (auto &ae : cfg.analog_events)
    ae.fired_this_window = false;

state.t_icarus_target  = t_target;
state.gate_master_time = t_now;

DBG("ensure_spice_sync: BLOCKING  icarus=%.6g ns  lookahead_target=%.6g ns  (Δ=%.3g ns)",
    t_now*1e9, t_target*1e9, Δ*1e9);

pipesem_wait(&state.sem_analog_done);

if (state.shutting_down) { vpi_control(vpiFinish, 0); return false; }

state.last_handshake_icarus_time = t_now;

// ── Analog event: early wake ──────────────────────────────────────────────
if (state.analog_event_pending) {
    double t_event = state.analog_event_time;
    int    ev_id   = state.analog_event_id;
    state.analog_event_pending = 0;  // consume before posting digital_done

    // Update exposed reals (SPICE paused, data is consistent at T_event):
    update_exposed_reals();
    flush_dac_alters();
    pipesem_post(&state.sem_digital_done);  // SPICE resumes from T_event

    // Inject Verilog event at T_event via cbAfterDelay:
    double delta_sec   = t_event - t_now;  // always > 0 (T_event > T_now guaranteed)
    uint64_t delta_ticks = (uint64_t)(delta_sec / state.tick_to_sec + 0.5);

    struct AECbData {
        int    ev_id;
        double t_event;
        char   msg[256];
    };
    auto *cbd_data  = new AECbData;
    cbd_data->ev_id  = ev_id;
    cbd_data->t_event = t_event;
    strncpy(cbd_data->msg, state.analog_event_msg, 255);

    s_vpi_time delay_t = { vpiSimTime,
                            (PLI_UINT32)(delta_ticks >> 32),
                            (PLI_UINT32)(delta_ticks & 0xFFFFFFFF), 0.0 };
    s_cb_data  cbd;  memset(&cbd, 0, sizeof(cbd));
    cbd.reason    = cbAfterDelay;
    cbd.cb_rtn    = on_analog_event_inject;
    cbd.time      = &delay_t;
    cbd.user_data = (PLI_BYTE8*)cbd_data;

    vpiHandle h = vpi_register_cb(&cbd);
    if (!h) {
        fprintf(stderr, "[bridge] WARNING: cbAfterDelay failed for analog_event[%d]\n", ev_id);
        delete cbd_data;
    } else {
        vpi_free_object(h);
        INFO("[analog_event] cbAfterDelay registered +%.3g ps → fires at %.6g ns",
             delta_sec * 1e12, t_event * 1e9);
    }

    return true;  // data is valid at T_event
}

// ── Normal path (SPICE reached planned target) ────────────────────────────
update_exposed_reals();
flush_dac_alters();
pipesem_post(&state.sem_digital_done);
return true;
```

---

## `on_analog_event_inject` — the cbAfterDelay callback

```cpp
// Fires on the Icarus thread at VPI time T_event.
// At this point: analog_voltages[] holds the T_event snapshot (frozen since
// ensure_spice_sync), and update_exposed_reals() was already called.
// The Verilog testbench sees updated `real` variables.
// Our job: write the event metadata so the testbench can react.
static PLI_INT32 on_analog_event_inject(p_cb_data cbd) {
    struct AECbData { int ev_id; double t_event; char msg[256]; };
    auto *d = (AECbData*)cbd->user_data;
    if (!d) return 0;

    INFO("[analog_event] INJECT: t=%.6g ns  event[%d]: %s",
         d->t_event * 1e9, d->ev_id, d->msg);

    if (d->ev_id >= 0 && d->ev_id < (int)cfg.analog_events.size()) {
        auto &ae = cfg.analog_events[d->ev_id];

        // Write event time into Verilog real (testbench reads it in always @):
        if (ae.verilog_time_h) {
            s_vpi_value rv = { vpiRealVal, {.real = d->t_event} };
            vpi_put_value(ae.verilog_time_h, &rv, NULL, vpiNoDelay);
        }
        // Write event id into Verilog integer:
        if (ae.verilog_id_h) {
            s_vpi_value rv = { vpiIntVal, {.integer = (PLI_INT32)d->ev_id} };
            vpi_put_value(ae.verilog_id_h, &rv, NULL, vpiNoDelay);
        }
        // Optionally re-inject exposed reals (already done in ensure_spice_sync,
        // but if the testbench re-reads them in a later always @ block, they're fine):
        if (ae.do_expose)
            update_exposed_reals();
    }
    delete d;
    return 0;
}
```

---

## What the testbench sees

```verilog
// In the testbench — no bridge system tasks needed:
real   analog_event_time;   // written by bridge via time_var=
integer analog_event_id;    // written by bridge via id_var=

// React to analog event like any other signal change:
always @(analog_event_id) begin
    $display("t=%0t ANALOG EVENT [%0d] fired at t_analog=%.4f ns  Vout+=%.4f",
             $time, analog_event_id, analog_event_time*1e9, Vout_plus);
    // Vout_plus is already updated (update_exposed_reals ran at T_event)
    if (analog_event_id == 0)
        some_digital_control <= 1;  // react to event 0
end
```

---

## SPICE integrator netlist auto-generation (Strategy 2)

At `cbStartOfSimulation`, after parsing `cfg.analog_events`, for each entry with
`dur_use_spice_integ = true`, append to the netlist (via a temp file and
`ngSpice_Command("source ...")`) or directly via `ngSpice_Command("...")`:

```cpp
static void inject_spice_integrators() {
    for (auto &ae : cfg.analog_events) {
        if (ae.type != AnalogEventEntry::Type::DURATION) continue;
        if (!ae.dur_use_spice_integ) continue;

        // Generate unique node names:
        std::string cond_node  = "ae_cond_"  + std::to_string(ae.id);
        std::string integ_node = "ae_integ_" + std::to_string(ae.id);
        ae.dur_integ_node = integ_node;

        // B-source: condition (0 or 1):
        char cmd[512];
        snprintf(cmd, sizeof(cmd),
                 "B_ae_cond_%d  %s  0  V = if( %s(%s) %.4g, 1.0, 0.0 )",
                 ae.id, cond_node.c_str(),
                 ae.dur_above ? "V(" : "-(V(",
                 ae.spice_name.c_str(),
                 ae.dur_level);
        // ngspice "let" + "alter" can't add new elements after "run".
        // Must be done via a prespice file included before "run".
        // Implementation: write a temp .inc file, source it before run.
        // (See implementation note below)
    }
}
```

**Implementation note:** ngspice does not support adding new elements after `source`.
The integrator elements must be part of the netlist from the start.
Options:
1. Bridge writes a `_ae_generated.inc` file at startup and prepends
   `.include _ae_generated.inc` to the netlist (requires netlist modification).
2. Bridge calls `ngSpice_Command("source _ae_generated.sp")` before `run` in the
   `.control` block (the bridge already sets `co_sim` and controls the `.control` flow).
3. User manually adds the integrator elements to the netlist.

For the initial implementation, option 3 is simplest. The cfg key
`spice_integrator=yes` then just tells the bridge *which node to monitor*
(the user-named integrator output), without auto-generating anything:

```ini
analog_event_0 = duration ae_integ_0 above 5e-9 for 0s  | spice_integrator=yes label=hold_5ns
```

The user adds `B_ae_cond_0` and integrator to their netlist. The bridge
just monitors the named node and fires when its value exceeds `dur_hold`.

---

## Summary of all new/changed symbols

| Symbol | Kind | Notes |
|---|---|---|
| `AnalogEventEntry` | new struct | sentinel + action |
| `BridgeConfig::analog_events` | new field | vector of entries |
| `SharedState::spice_min_dt` | new field | adaptive lookahead |
| `SharedState::analog_event_pending` | new field | volatile int |
| `SharedState::analog_event_time` | new field | seconds |
| `SharedState::analog_event_id` | new field | entry index |
| `SharedState::analog_event_msg` | new field | char[256] |
| `evaluate_sentinels()` | new function | NGSpice thread, under lock |
| `on_analog_event_inject()` | new function | Icarus thread cbAfterDelay |
| `inject_spice_integrators()` | new function | startup, optional |
| `ensure_spice_sync()` | modified | lookahead arm + event dispatch |
| `ng_send_data()` | modified | calls evaluate_sentinels(), measures spice_min_dt |
| `cfg_load()` | modified | parses analog_event_N |
| `register_watch_callbacks()` | modified | resolves verilog_time_h, dlopen plugins |

---

## Thread-safety checklist

| Operation | Thread | Lock | Safe? |
|---|---|---|---|
| Read `analog_voltages[]` in `evaluate_sentinels` | NGSpice | Held | ✓ |
| Write `state.analog_event_pending` | NGSpice | Held | ✓ |
| Write `state.t_icarus_target` | NGSpice | Held | ✓ |
| Read `state.analog_event_pending` | Icarus | No lock | ✓ volatile |
| `ngSpice_Command()` for alters | NGSpice | NOT held | ✓ required |
| `vpi_put_value()` in `on_analog_event_inject` | Icarus | No lock | ✓ VPI owns |
| `update_exposed_reals()` | Icarus | No lock | ✓ SPICE paused |
| `new AECbData` | Icarus | No lock | ✓ heap |
| `delete AECbData` | Icarus (callback) | No lock | ✓ same thread |
| `cfg.analog_events[]` read in hot path | NGSpice | Held | ✓ read-only after init |
