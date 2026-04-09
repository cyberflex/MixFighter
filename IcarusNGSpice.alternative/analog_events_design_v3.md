# Analog Event System — Definitive Design (v3)

This supersedes v1 and v2. All three open questions are now resolved definitively.

---

## Resolved questions

### Q1: Can `cbAfterDelay` replace a config-supplied lookahead window?

**Partially yes — but the mechanism is different from what was first imagined.**

`cbAfterDelay` cannot be called from the NGSpice thread (`ng_send_data` context) —
VPI is not thread-safe and Icarus will crash or corrupt state if called from there.
It can only be called from the **Icarus thread**, which means it can only be called
*after* Icarus unblocks from `pipesem_wait`.

The correct sequence is:

```
A. Icarus @ T_now: arm gate to T_now+Δ, block on sem_analog_done
B. SPICE runs, sentinel fires at T_event  (T_now < T_event < T_now+Δ)
C. SPICE gate trips early → posts sem_analog_done, waits sem_digital_done
D. Icarus unblocks — still at VPI time T_now
E. Icarus calls vpi_register_cb(cbAfterDelay, T_event − T_now)  ← valid: > 0
F. Icarus posts sem_digital_done, returns from ensure_spice_sync
G. SPICE resumes from T_event
H. Icarus event loop advances — hits T_event before T_next_digital → fires callback
I. Callback at VPI time T_event: writes injected Verilog signals, testbench reacts
```

Step E is the only place `cbAfterDelay` appears, and it is always called on the
Icarus thread. Since `T_event > T_now`, the delay is always positive — always valid.

So `cbAfterDelay` **replaces** the need for the user to specify anything: Icarus
"stops at 5.001 ns" because the bridge registers a callback there in step E.
No `analog_event_lookahead_ns` config key is needed by the user.

### Q2: What is Δ (the SPICE lookahead window)?

Δ does not need to be exact. It just controls how far ahead SPICE runs before
the next forced Icarus wakeup. Any of these outcomes is correct:

- **Analog event fires at T_event < Δ:** early wake, cbAfterDelay injected at T_event ✓
- **No event, SPICE reaches Δ:** normal sync, Icarus advances to T_now+Δ ✓
- **Δ too small:** extra wakeup, no incorrectness — just slightly more overhead ✓
- **Δ too large:** SPICE waits at the gate until Icarus catches up at T_next_digital ✓

The adaptive formula requires no configuration:

```
Δ = T_now − T_prev_handshake                         (inter-event interval)
  clamped to: max(Δ, spice_min_dt × 10, 1 ns)        (bootstrap / lower bound)
              min(Δ, 10 µs)                           (sanity upper bound)
```

`spice_min_dt` is measured from two consecutive `ng_send_data` calls (first
observed positive `Δt` between them). Available within the first few SPICE steps.
Until it's known, 1 ns is a safe fallback.

### Q3: Duration/energy sentinel implementation

**Three strategies with clear recommendations:**

| Strategy | Accuracy | Netlist change | Recommended for |
|---|---|---|---|
| C++ accumulator | SPICE output-step level | None | Default, always available |
| B-source + C integrator | Full SPICE solver accuracy | User adds 2 lines | High accuracy needs |
| OpenVAF/OSDI `idt()` model | Full SPICE solver accuracy | Pre-compiled .osdi | Reusable model library |

The C++ accumulator is correct for nearly all use cases: ngspice's adaptive timestep
already sub-divides where accuracy matters (fast transients), and `ng_send_data` is
called at each output step — which is typically 10–100× finer than the signal period
being integrated.

---

## Complete execution flow diagram

```
╔══════════════════════════════════════════════════════════════════════════╗
║  ICARUS THREAD                       NGSPICE THREAD                     ║
╠══════════════════════════════════════════════════════════════════════════╣
║                                                                          ║
║  ensure_spice_sync() called at T_now:                                    ║
║    if T_now == T_prev: return (same tick, no-op)                        ║
║                                                                          ║
║    Δ = max(T_now − T_prev, spice_min_dt×10, 1ns)                       ║
║    reset fired_this_window on all sentinels                              ║
║    state.t_icarus_target = T_now + Δ                                    ║
║    block on sem_analog_done ──────────────────────────────────────┐     ║
║                                                                    │     ║
║                              ng_send_data at each SPICE step T_s: │     ║
║                                fill analog_voltages[] (under lock) │     ║
║                                measure spice_min_dt               │     ║
║                                evaluate_sentinels(T_s):           │     ║
║                                  for each AnalogEventEntry:       │     ║
║                                    check condition                │     ║
║                                    if fires:                      │     ║
║                                      record event                 │     ║
║                                      t_icarus_target = T_s       │     ║
║                                      (gate now trips at T_s)     │     ║
║                                unlock mutex                        │     ║
║                                run alter actions (no mutex)        │     ║
║                                gate check:                         │     ║
║                                  T_s < t_target → return 0        │     ║
║                                  T_s >= t_target:                 │     ║
║                                    disarm (→ DBL_MAX)             │     ║
║                                    post sem_analog_done ──────────┘     ║
║                                    wait sem_digital_done ────────┐      ║
║                                                                   │      ║
║  unblocked (still at VPI time T_now):                            │      ║
║    update_exposed_reals()   ← T_event snapshot injected          │      ║
║    flush_dac_alters()                                             │      ║
║                                                                   │      ║
║    if analog_event_pending:                                       │      ║
║      compute delta_ticks = (T_event − T_now) / tick_to_sec      │      ║
║      vpi_register_cb(cbAfterDelay, delta_ticks)  ← KEY STEP      │      ║
║      clear analog_event_pending                                   │      ║
║                                                                   │      ║
║    post sem_digital_done ─────────────────────────────────────────┘      ║
║    return from ensure_spice_sync                                         ║
║                                    SPICE resumes from T_event            ║
║                                                                          ║
║  Icarus event loop: T_now → ... → T_event (cbAfterDelay fires!) → ...  ║
║                                                                          ║
║  on_analog_event_inject() at VPI time T_event:                          ║
║    write event metadata to Verilog reals/integers                        ║
║    (exposed analog reals already injected above)                         ║
║    testbench always @(analog_event_id) reacts normally                  ║
║                                                                          ║
╚══════════════════════════════════════════════════════════════════════════╝
```

---

## Data structures

### `AnalogEventEntry`

```cpp
struct AnalogEventEntry {
    int         id;
    std::string label;       // optional, for log messages

    enum class Type { THRESHOLD, WINDOW, DURATION, DERIVATIVE, PLUGIN } type;

    // Which SPICE node to monitor (resolved at ng_send_init_data time)
    std::string spice_name;
    int         spice_idx = -1;

    // ── THRESHOLD: fires on V crossing a level ────────────────────────────
    double threshold  = 0.0;
    enum class Edge { RISING, FALLING, BOTH } edge = Edge::BOTH;
    double hysteresis = 0.0;   // re-arm deadband (V)
    double prev_value = 0.0;   // state: V at previous ng_send_data call
    bool   armed      = true;  // state: false while inside hysteresis deadband

    // ── WINDOW: fires when V leaves [win_lo, win_hi] ──────────────────────
    double win_lo    = 0.0;
    double win_hi    = 1.8;
    bool   in_window = true;   // state: initialised on first ng_send_data call

    // ── DURATION: fires when condition holds for >= dur_hold seconds ───────
    //   OR when ∫ V·condition dt >= dur_energy (volt-seconds)
    //
    //   Condition: V(node) > dur_level  (if dur_above=true)
    //              V(node) < dur_level  (if dur_above=false)
    //
    //   C++ accumulator (default, Strategy 1):
    double dur_level        = 0.0;
    bool   dur_above        = true;
    double dur_hold         = 0.0;   // seconds; 0 = use energy only
    double dur_energy       = 0.0;   // V·s;     0 = use time only
    bool   dur_reset_on_exit = true; // reset accumulators when condition turns false
    // accumulator state (updated every ng_send_data call):
    double dur_accum_time   = 0.0;
    double dur_accum_energy = 0.0;
    double dur_prev_t       = -1.0;
    double dur_prev_v       = 0.0;

    // ── DERIVATIVE: fires when |dV/dt| > deriv_threshold (V/s) ───────────
    double deriv_threshold = 0.0;
    double deriv_prev_v    = 0.0;
    double deriv_prev_t    = -1.0;

    // ── PLUGIN: user .so function ─────────────────────────────────────────
    // Signature: bool fn(double t, const double* v, int n, void* ud, char* msg256)
    typedef bool (*PluginFn)(double, const double*, int, void*, char*);
    PluginFn    plugin_fn  = nullptr;
    void*       plugin_ud  = nullptr;
    std::string plugin_so;
    std::string plugin_sym;

    // ── Actions on fire ───────────────────────────────────────────────────
    bool   do_inject = true;   // register cbAfterDelay into Icarus
    bool   do_expose = true;   // call update_exposed_reals() at T_event
    struct AlterAction { std::string source; double value; };
    std::vector<AlterAction> alters;  // alter SPICE sources (NGSpice thread, no mutex)

    // Verilog variables to write at T_event (resolved at cbStartOfSimulation):
    std::string verilog_time_var;    // `real` — receives T_event in seconds
    vpiHandle   verilog_time_h = nullptr;
    std::string verilog_id_var;      // `integer` — receives event id N
    vpiHandle   verilog_id_h   = nullptr;

    // ── Per-window dedup ──────────────────────────────────────────────────
    // Reset at the start of each ensure_spice_sync call.
    bool fired_this_window = false;
};
```

### `SharedState` additions

```cpp
double          spice_min_dt;           // smallest observed SPICE output Δt (s)
volatile int    analog_event_pending;   // 1 = sentinel fired, awaiting cbAfterDelay
double          analog_event_time;      // T_event in seconds
int             analog_event_id;        // index into cfg.analog_events[]
char            analog_event_msg[256];  // sentinel log message
```

### `BridgeConfig` addition

```cpp
std::vector<AnalogEventEntry> analog_events;
```

---

## cfg syntax

```ini
# ── Duration sentinels (the primary use case) ─────────────────────────────

# "outp has been above 0.9×vref for at least 5 ns"
analog_event_0 = duration outp above 0.9*vref for 5ns

# "outp has been below 0.1×vref for at least 2 ns"
analog_event_1 = duration outp below 0.1*vref for 2ns

# Energy: ∫ V·condition dt > 4.5 V·ns  (vref=1.8, threshold=0.9*vref=1.62)
analog_event_2 = duration outp above 0.9*vref energy 4.5e-9

# Both conditions (fires when either is satisfied):
analog_event_3 = duration dac_p above 0.9*vref for 3ns energy 2.7e-9

# ── Other sentinels ───────────────────────────────────────────────────────

# Threshold with hysteresis
analog_event_4 = threshold outp rising 1.2     | hysteresis=0.05

# Window exit
analog_event_5 = window outp 0.15 1.65

# Rate of change > 1 GV/s
analog_event_6 = derivative outp 1e9

# User plugin
analog_event_7 = plugin ./libmycheck.so::check_sar_glitch

# ── Attribute syntax (after the | separator) ─────────────────────────────
# label=NAME          log label
# hysteresis=V        (threshold) re-arm deadband in volts
# reset=yes|no        (duration) reset accumulators on condition exit (default: yes)
# energy=V_s          (duration) energy threshold in volt-seconds
# inject=yes|no       register cbAfterDelay (default: yes)
# expose=yes|no       call update_exposed_reals at T_event (default: yes)
# alter=SOURCE,V      ngSpice_Command("alter SOURCE dc=V") at T_event
# time_var=HIER.PATH  write T_event (s) into this Verilog `real`
# id_var=HIER.PATH    write event id N into this Verilog `integer`
```

### Parsing `duration` lines

```
analog_event_N = duration <node> above|below <level_expr> [for <time>] [energy <Vt>]

<level_expr> examples:  0.9*vref   0.1*vref   1.62   0.18
<time>       examples:  5ns  2.5ns  100ps  1us
<Vt>         examples:  4.5e-9  2.7e-9   (volt-seconds)
```

`vref` in `<level_expr>` is resolved from `cfg.named_voltages["vref"]` at parse time,
so it follows whatever the user sets in the config.

---

## `evaluate_sentinels()` — full implementation

Called from `ng_send_data`, **under `state.lock`**, on the NGSpice thread.
Reads `analog_voltages[]` (safe: filled just before, lock held).
Does NOT call `ngSpice_Command` (requires no lock; done by caller after unlock).

```cpp
// Staging area for alter commands fired by a sentinel.
// Filled under lock, executed by the caller after unlock.
static std::vector<AnalogEventEntry::AlterAction> g_pending_alters;

static void evaluate_sentinels(double t_spice) {
    // Already have an event queued — don't overwrite.
    if (state.analog_event_pending) return;

    char msg[256];

    for (auto &ae : cfg.analog_events) {
        if (ae.fired_this_window) continue;

        double v = (ae.spice_idx >= 0 &&
                    ae.spice_idx < NETLIST_ANALOG_VOLTAGES_MAX)
                   ? state.analog_voltages[ae.spice_idx] : 0.0;
        bool fires = false;
        msg[0] = '\0';

        switch (ae.type) {

        // ── THRESHOLD ──────────────────────────────────────────────────────
        case AnalogEventEntry::Type::THRESHOLD: {
            bool cross = false;
            if (ae.edge == AnalogEventEntry::Edge::RISING ||
                ae.edge == AnalogEventEntry::Edge::BOTH)
                cross |= (ae.prev_value < ae.threshold) && (v >= ae.threshold);
            if (ae.edge == AnalogEventEntry::Edge::FALLING ||
                ae.edge == AnalogEventEntry::Edge::BOTH)
                cross |= (ae.prev_value > ae.threshold) && (v <= ae.threshold);

            if (cross && ae.armed) {
                fires    = true;
                ae.armed = false;
                snprintf(msg, sizeof(msg),
                    "threshold[%d] '%s' crossed %.4gV (%.4g→%.4g)",
                    ae.id, ae.spice_name.c_str(),
                    ae.threshold, ae.prev_value, v);
            }
            // Hysteresis re-arm
            if (!ae.armed) {
                bool recover =
                    (ae.edge == AnalogEventEntry::Edge::RISING  && v < ae.threshold - ae.hysteresis)
                 || (ae.edge == AnalogEventEntry::Edge::FALLING && v > ae.threshold + ae.hysteresis)
                 || (ae.edge == AnalogEventEntry::Edge::BOTH
                     && (v < ae.threshold - ae.hysteresis
                         || v > ae.threshold + ae.hysteresis));
                if (recover) ae.armed = true;
            }
            ae.prev_value = v;
            break;
        }

        // ── WINDOW ────────────────────────────────────────────────────────
        case AnalogEventEntry::Type::WINDOW: {
            bool now_in = (v >= ae.win_lo && v <= ae.win_hi);
            if (ae.in_window != now_in) {
                fires = true;
                snprintf(msg, sizeof(msg),
                    "window[%d] '%s' %s [%.4g, %.4g] v=%.4g",
                    ae.id, ae.spice_name.c_str(),
                    now_in ? "re-entered" : "exited",
                    ae.win_lo, ae.win_hi, v);
            }
            ae.in_window = now_in;
            break;
        }

        // ── DURATION ─────────────────────────────────────────────────────
        // Accumulates time and energy while condition is true.
        // Resets accumulator when condition turns false (if dur_reset_on_exit).
        // Fires when either accum_time >= dur_hold OR accum_energy >= dur_energy.
        //
        // Integration accuracy: SPICE adaptive step drives ng_send_data frequency.
        // During fast transients, SPICE uses small steps → fine-grained accumulation.
        // During slow phases, SPICE uses large steps → coarse but the signal is
        // not changing rapidly anyway. This matches physical reality.
        case AnalogEventEntry::Type::DURATION: {
            bool cond = ae.dur_above ? (v > ae.dur_level) : (v < ae.dur_level);

            if (ae.dur_prev_t >= 0.0) {
                double dt = t_spice - ae.dur_prev_t;
                if (dt > 0.0) {
                    if (cond) {
                        // Trapezoidal integration for energy: (v + prev_v)/2 * dt
                        double v_avg = (v + ae.dur_prev_v) * 0.5;
                        ae.dur_accum_time   += dt;
                        ae.dur_accum_energy += v_avg * dt;
                    } else if (ae.dur_reset_on_exit) {
                        ae.dur_accum_time   = 0.0;
                        ae.dur_accum_energy = 0.0;
                    }
                }
            }
            ae.dur_prev_t = t_spice;
            ae.dur_prev_v = v;

            bool time_ok   = (ae.dur_hold   > 0.0 && ae.dur_accum_time   >= ae.dur_hold);
            bool energy_ok = (ae.dur_energy  > 0.0 && ae.dur_accum_energy >= ae.dur_energy);
            fires = time_ok || energy_ok;

            if (fires)
                snprintf(msg, sizeof(msg),
                    "duration[%d] '%s' %s %.4gV: "
                    "t_accum=%.4g s (hold=%.4g s)  E_accum=%.4g V·s (thr=%.4g V·s)",
                    ae.id, ae.spice_name.c_str(),
                    ae.dur_above ? "above" : "below", ae.dur_level,
                    ae.dur_accum_time,   ae.dur_hold,
                    ae.dur_accum_energy, ae.dur_energy);
            break;
        }

        // ── DERIVATIVE ───────────────────────────────────────────────────
        case AnalogEventEntry::Type::DERIVATIVE: {
            if (ae.deriv_prev_t >= 0.0) {
                double dt = t_spice - ae.deriv_prev_t;
                if (dt > 1e-25) {
                    double dvdt = (v - ae.deriv_prev_v) / dt;
                    if (std::abs(dvdt) > ae.deriv_threshold) {
                        fires = true;
                        snprintf(msg, sizeof(msg),
                            "derivative[%d] '%s' dV/dt=%.4g V/s (thr=%.4g V/s)",
                            ae.id, ae.spice_name.c_str(),
                            dvdt, ae.deriv_threshold);
                    }
                }
            }
            ae.deriv_prev_v = v;
            ae.deriv_prev_t = t_spice;
            break;
        }

        // ── PLUGIN ────────────────────────────────────────────────────────
        case AnalogEventEntry::Type::PLUGIN:
            if (ae.plugin_fn)
                fires = ae.plugin_fn(t_spice, state.analog_voltages,
                                     (int)sig_map.names.size(),
                                     ae.plugin_ud, msg);
            break;
        }

        if (!fires) continue;

        // ── Record the event ───────────────────────────────────────────────
        ae.fired_this_window       = true;
        state.analog_event_pending = 1;
        state.analog_event_time    = t_spice;
        state.analog_event_id      = ae.id;
        strncpy(state.analog_event_msg, msg, 255);
        state.analog_event_msg[255] = '\0';

        // Override gate: trip at this SPICE timestep (not the planned target).
        if (t_spice < state.t_icarus_target)
            state.t_icarus_target = t_spice;

        // Stage alter actions for execution after mutex unlock:
        g_pending_alters = ae.alters;

        INFO("[sentinel] FIRED t=%.6g ns: %s", t_spice * 1e9, msg);
        return;   // first event wins; remainder deduped next window
    }
}
```

---

## `ng_send_data` modifications

Two small additions to the existing function body:

```cpp
// ── 1. Measure minimum SPICE output step (for adaptive lookahead) ──────────
// Run BEFORE the mutex unlock. Use two consecutive calls to get first Δt.
{
    static double s_prev_spice_t = -1.0;
    if (s_prev_spice_t >= 0.0 && state.spice_min_dt <= 0.0) {
        double dt = state.sim_time_analog - s_prev_spice_t;
        if (dt > 0.0) state.spice_min_dt = dt;
    }
    s_prev_spice_t = state.sim_time_analog;
}

// ── 2. Evaluate sentinels (under mutex, NGSpice thread) ────────────────────
if (!cfg.analog_events.empty() && sig_map.ready) {
    evaluate_sentinels(state.sim_time_analog);   // may set analog_event_pending
}

pthread_mutex_unlock(&state.lock);   // ← existing unlock

// ── 3. Execute staged alter actions (after unlock — ngSpice_Command safe here) ──
if (!g_pending_alters.empty()) {
    for (auto &alt : g_pending_alters) {
        char cmd[128];
        snprintf(cmd, sizeof(cmd), "alter %s dc=%g",
                 alt.source.c_str(), alt.value);
        INFO("[sentinel] alter: %s", cmd);
        ngSpice_Command(cmd);
    }
    g_pending_alters.clear();
}

// (existing gate check and handshake follow unchanged)
```

---

## `ensure_spice_sync` modifications

Replace the "arm gate" section and add event dispatch after the semaphore wait:

```cpp
static bool ensure_spice_sync(void) {
    s_vpi_time vt; vt.type = vpiSimTime;
    vpi_get_time(NULL, &vt);
    double t_now = (double)(((uint64_t)vt.high << 32) | (uint64_t)vt.low)
                   * state.tick_to_sec;

    if (t_now <= state.last_handshake_icarus_time)
        return true;   // same timestep — already synced, no-op

    // ── Adaptive lookahead window Δ ────────────────────────────────────────
    // If no analog_events configured: Δ = 0 (t_target = t_now), identical
    // to existing behaviour — SPICE runs to exactly t_now, no lookahead.
    double t_target;
    if (cfg.analog_events.empty()) {
        t_target = t_now;
    } else {
        double delta = t_now - state.last_handshake_icarus_time;
        // Bootstrap / lower bound:
        double min_delta = (state.spice_min_dt > 0.0)
                           ? state.spice_min_dt * 10.0
                           : 1e-9;   // 1 ns safe default before spice_min_dt known
        if (delta < min_delta) delta = min_delta;
        if (delta > 10e-6)     delta = 10e-6;   // 10 µs sanity cap
        t_target = t_now + delta;

        // Reset per-window dedup for all sentinels:
        for (auto &ae : cfg.analog_events)
            ae.fired_this_window = false;

        DBG("ensure_spice_sync: lookahead Δ=%.3g ns  target=%.6g ns",
            delta * 1e9, t_target * 1e9);
    }

    state.t_icarus_target  = t_target;
    state.gate_master_time = t_now;

    DBG("ensure_spice_sync: BLOCKING icarus=%.6g ns  target=%.6g ns",
        t_now * 1e9, t_target * 1e9);

    pipesem_wait(&state.sem_analog_done);

    if (state.shutting_down) {
        vpi_control(vpiFinish, 0);
        return false;
    }

    state.last_handshake_icarus_time = t_now;
    update_exposed_reals();
    flush_dac_alters();

    // ── Analog event injection ─────────────────────────────────────────────
    // Must happen BEFORE post(digital_done) so SPICE does not resume until
    // we have registered the cbAfterDelay and read all state we need.
    if (state.analog_event_pending) {
        double t_event = state.analog_event_time;  // T_now < T_event <= T_target
        int    ev_id   = state.analog_event_id;
        // Consume the flag before posting digital_done to prevent a race
        // if SPICE immediately fires another sentinel after resuming:
        state.analog_event_pending = 0;

        // Compute delay in simulation ticks (always positive):
        double   delta_sec   = t_event - t_now;  // guaranteed > 0
        uint64_t delta_ticks = (uint64_t)(delta_sec / state.tick_to_sec + 0.5);
        if (delta_ticks == 0) delta_ticks = 1;   // never 0 ticks

        // Allocate callback payload (heap — freed by the callback):
        struct AEPayload {
            int    ev_id;
            double t_event;
            char   msg[256];
        };
        auto *payload    = new AEPayload;
        payload->ev_id   = ev_id;
        payload->t_event = t_event;
        strncpy(payload->msg, state.analog_event_msg, 255);
        payload->msg[255] = '\0';

        s_vpi_time delay_t;
        delay_t.type = vpiSimTime;
        delay_t.high = (PLI_UINT32)(delta_ticks >> 32);
        delay_t.low  = (PLI_UINT32)(delta_ticks & 0xFFFFFFFFULL);
        delay_t.real = 0.0;

        s_cb_data cbd;
        memset(&cbd, 0, sizeof(cbd));
        cbd.reason    = cbAfterDelay;
        cbd.cb_rtn    = on_analog_event_inject;
        cbd.time      = &delay_t;
        cbd.user_data = (PLI_BYTE8*)payload;

        vpiHandle h = vpi_register_cb(&cbd);
        if (!h) {
            fprintf(stderr,
                "[bridge] WARNING: cbAfterDelay failed for analog_event[%d] "
                "at t=%.6g ns\n", ev_id, t_event * 1e9);
            delete payload;
        } else {
            vpi_free_object(h);
            INFO("[analog_event] cbAfterDelay +%.3g ps → Icarus fires at %.6g ns",
                 delta_sec * 1e12, t_event * 1e9);
        }
    }

    pipesem_post(&state.sem_digital_done);   // SPICE resumes

    DBG("ensure_spice_sync: done  spice=%.6g ns", state.sim_time_analog * 1e9);
    return true;
}
```

---

## `on_analog_event_inject` — the cbAfterDelay callback

```cpp
// Fires on the Icarus thread at VPI time = T_event.
// At this point: analog_voltages[] holds the T_event snapshot (frozen since
// ensure_spice_sync called update_exposed_reals). Verilog `real` variables
// already carry the injected values. This callback writes the event metadata
// so the testbench can react via `always @(analog_event_id)`.
static PLI_INT32 on_analog_event_inject(p_cb_data cbd) {
    struct AEPayload { int ev_id; double t_event; char msg[256]; };
    auto *d = (AEPayload*)cbd->user_data;
    if (!d) return 0;

    INFO("[analog_event] FIRED at t=%.6g ns  event[%d]: %s",
         d->t_event * 1e9, d->ev_id, d->msg);

    if (d->ev_id >= 0 && d->ev_id < (int)cfg.analog_events.size()) {
        auto &ae = cfg.analog_events[d->ev_id];

        if (ae.verilog_time_h) {
            s_vpi_value rv;
            rv.format     = vpiRealVal;
            rv.value.real = d->t_event;
            vpi_put_value(ae.verilog_time_h, &rv, NULL, vpiNoDelay);
        }
        if (ae.verilog_id_h) {
            s_vpi_value rv;
            rv.format        = vpiIntVal;
            rv.value.integer = (PLI_INT32)d->ev_id;
            vpi_put_value(ae.verilog_id_h, &rv, NULL, vpiNoDelay);
        }
    }
    delete d;
    return 0;
}
```

---

## cfg parser extension

Inside `cfg_load`, add before the scalar fall-through:

```cpp
if (k.rfind("analog_event_", 0) == 0) {
    int id = -1;
    try { id = std::stoi(k.substr(13)); } catch(...) {}
    if (id < 0) {
        fprintf(stderr, "[bridge cfg] WARNING: bad analog_event key '%s'\n", k.c_str());
        continue;
    }

    // Split body and attributes on " | "
    std::string body = v, attrs;
    auto pipe = v.find(" | ");
    if (pipe != std::string::npos) {
        body  = v.substr(0, pipe); cfg_trim(body);
        attrs = v.substr(pipe + 3); cfg_trim(attrs);
    }

    AnalogEventEntry ae;
    ae.id = id;
    auto toks = cfg_split(body, ' ');
    if (toks.empty()) continue;

    // ── duration <node> above|below <level_expr> [for <time>] [energy <Vt>] ──
    if (toks[0] == "duration" && toks.size() >= 4) {
        ae.type       = AnalogEventEntry::Type::DURATION;
        ae.spice_name = toks[1];
        ae.dur_above  = (toks[2] == "above");

        // Resolve level expression: may contain "*" e.g. "0.9*vref"
        ae.dur_level = cfg_resolve_expr(toks[3]);  // see helper below

        // Scan remaining tokens for "for <time>" and "energy <Vt>"
        for (size_t i = 4; i < toks.size(); ++i) {
            if (toks[i] == "for" && i + 1 < toks.size()) {
                ae.dur_hold = cfg_parse_time(toks[++i]);   // e.g. "5ns" → 5e-9
            } else if (toks[i] == "energy" && i + 1 < toks.size()) {
                try { ae.dur_energy = std::stod(toks[++i]); } catch(...) {}
            }
        }
    }
    // ── threshold <node> rising|falling|both <level> ──────────────────────
    else if (toks[0] == "threshold" && toks.size() >= 4) {
        ae.type       = AnalogEventEntry::Type::THRESHOLD;
        ae.spice_name = toks[1];
        std::string e = toks[2];
        ae.edge = (e == "rising")  ? AnalogEventEntry::Edge::RISING
                : (e == "falling") ? AnalogEventEntry::Edge::FALLING
                                   : AnalogEventEntry::Edge::BOTH;
        ae.threshold = cfg_resolve_expr(toks[3]);
    }
    // ── window <node> <lo> <hi> ───────────────────────────────────────────
    else if (toks[0] == "window" && toks.size() >= 4) {
        ae.type       = AnalogEventEntry::Type::WINDOW;
        ae.spice_name = toks[1];
        ae.win_lo     = cfg_resolve_expr(toks[2]);
        ae.win_hi     = cfg_resolve_expr(toks[3]);
    }
    // ── derivative <node> <threshold_V_per_s> ────────────────────────────
    else if (toks[0] == "derivative" && toks.size() >= 3) {
        ae.type            = AnalogEventEntry::Type::DERIVATIVE;
        ae.spice_name      = toks[1];
        ae.deriv_threshold = cfg_resolve_expr(toks[2]);
    }
    // ── plugin <path.so>::<symbol> ────────────────────────────────────────
    else if (toks[0] == "plugin" && toks.size() >= 2) {
        ae.type = AnalogEventEntry::Type::PLUGIN;
        auto sep = toks[1].find("::");
        if (sep != std::string::npos) {
            ae.plugin_so  = toks[1].substr(0, sep);
            ae.plugin_sym = toks[1].substr(sep + 2);
        }
    }
    else {
        fprintf(stderr, "[bridge cfg] WARNING: unrecognised analog_event body: '%s'\n",
                body.c_str());
        continue;
    }

    // ── Parse attribute list ───────────────────────────────────────────────
    cfg_parse_analog_event_attrs(attrs, ae);
    cfg.analog_events.push_back(ae);
    continue;
}
```

### Two small cfg helpers needed

```cpp
// Resolve a token that may be a named voltage, a literal, or a simple product
// like "0.9*vref".  Returns 0.0 and warns on failure.
static double cfg_resolve_expr(const std::string &expr) {
    // Try direct named voltage or literal first:
    double v;
    if (cfg_resolve_voltage(expr, "analog_event level", &v)) return v;
    // Try  A * B  where one of A, B is a named voltage:
    auto star = expr.find('*');
    if (star != std::string::npos) {
        std::string lhs = expr.substr(0, star), rhs = expr.substr(star + 1);
        cfg_trim(lhs); cfg_trim(rhs);
        double a, b;
        bool a_ok = cfg_resolve_voltage(lhs, "expr lhs", &a);
        bool b_ok = cfg_resolve_voltage(rhs, "expr rhs", &b);
        if (a_ok && b_ok) return a * b;
    }
    return 0.0;
}

// Parse a time string: "5ns" → 5e-9, "100ps" → 1e-10, "1us" → 1e-6, "2.5ns" → 2.5e-9
static double cfg_parse_time(const std::string &s) {
    double v = 0.0;
    try { v = std::stod(s); } catch(...) { return 0.0; }
    if (s.find("ps") != std::string::npos) return v * 1e-12;
    if (s.find("ns") != std::string::npos) return v * 1e-9;
    if (s.find("us") != std::string::npos) return v * 1e-6;
    if (s.find("ms") != std::string::npos) return v * 1e-3;
    return v;  // bare number treated as seconds
}
```

---

## `register_watch_callbacks` additions

At `cbStartOfSimulation`, after existing handle resolution:

```cpp
// ── Resolve analog_event Verilog variable handles ────────────────────────
for (auto &ae : cfg.analog_events) {
    if (!ae.verilog_time_var.empty()) {
        ae.verilog_time_h = vpi_handle_by_name(
            const_cast<char*>(ae.verilog_time_var.c_str()), NULL);
        if (!ae.verilog_time_h)
            fprintf(stderr, "[bridge analog_event] WARNING: time_var '%s' not found\n",
                    ae.verilog_time_var.c_str());
    }
    if (!ae.verilog_id_var.empty()) {
        ae.verilog_id_h = vpi_handle_by_name(
            const_cast<char*>(ae.verilog_id_var.c_str()), NULL);
        if (!ae.verilog_id_h)
            fprintf(stderr, "[bridge analog_event] WARNING: id_var '%s' not found\n",
                    ae.verilog_id_var.c_str());
    }
    // dlopen plugin .so:
    if (ae.type == AnalogEventEntry::Type::PLUGIN &&
        !ae.plugin_so.empty() && !ae.plugin_sym.empty()) {
        void *handle = dlopen(ae.plugin_so.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!handle) {
            fprintf(stderr, "[bridge analog_event] WARNING: dlopen('%s') failed: %s\n",
                    ae.plugin_so.c_str(), dlerror());
        } else {
            ae.plugin_fn = (AnalogEventEntry::PluginFn)
                            dlsym(handle, ae.plugin_sym.c_str());
            if (!ae.plugin_fn)
                fprintf(stderr, "[bridge analog_event] WARNING: dlsym('%s') failed: %s\n",
                        ae.plugin_sym.c_str(), dlerror());
            else
                fprintf(stderr, "[bridge analog_event] plugin[%d] loaded: %s::%s\n",
                        ae.id, ae.plugin_so.c_str(), ae.plugin_sym.c_str());
        }
    }
}

// ── Resolve spice_idx for analog_events ──────────────────────────────────
// (Called again at ng_send_init_data time when sig_map is ready; this is a
// no-op here — spice_idx starts at -1 and is filled in ng_send_init_data.)
```

Inside `ng_send_init_data`, after `sig_map.build()`:

```cpp
for (auto &ae : cfg.analog_events) {
    if (ae.type == AnalogEventEntry::Type::PLUGIN) continue;
    ae.spice_idx = sig_map.index_of(ae.spice_name);
    if (ae.spice_idx < 0)
        fprintf(stderr,
            "[bridge analog_event] WARNING: event[%d] node '%s' not in sig_map\n",
            ae.id, ae.spice_name.c_str());
    else
        fprintf(stderr,
            "[bridge analog_event] event[%d] '%s' → sig_map[%d]\n",
            ae.id, ae.spice_name.c_str(), ae.spice_idx);
}
```

---

## Example testbench usage

```verilog
// In digital_controller.v — no system tasks needed beyond $spice_sync():

real    analog_event_time;   // written by bridge (time_var=tb_mixed.dut.analog_event_time)
integer analog_event_id;     // written by bridge (id_var=tb_mixed.dut.analog_event_id)

// React to analog events like any normal signal change:
always @(analog_event_id) begin
    $display("t=%0t ns: ANALOG EVENT [%0d] at %.4f ns  Vout+=%.4f V  outp=%s",
             $time, analog_event_id,
             analog_event_time * 1e9, Vout_plus,
             Vout_plus > 0.9 ? "HIGH" : "LOW");

    case (analog_event_id)
        0: begin  // "outp above 0.9*vref for 5ns"
            // Comparator output has been high long enough — latch it
            comp_result <= 1;
        end
        1: begin  // "outp below 0.1*vref for 2ns"
            comp_result <= 0;
        end
    endcase
end
```

```ini
# mixed_bridge.cfg:
analog_event_0 = duration outp above 0.9*vref for 5ns   | time_var=tb_mixed.dut.analog_event_time  id_var=tb_mixed.dut.analog_event_id
analog_event_1 = duration outp below 0.1*vref for 2ns   | time_var=tb_mixed.dut.analog_event_time  id_var=tb_mixed.dut.analog_event_id
```

---

## Thread-safety table

| Operation | Thread | Lock state | Safe |
|---|---|---|---|
| `evaluate_sentinels()` body | NGSpice | Held | ✓ |
| Read `analog_voltages[]` in sentinels | NGSpice | Held | ✓ |
| Write `state.analog_event_*` | NGSpice | Held | ✓ |
| Write `state.t_icarus_target` | NGSpice | Held | ✓ |
| `g_pending_alters` read/write | NGSpice | Before/after unlock | ✓ single thread |
| `ngSpice_Command()` for alters | NGSpice | NOT held | ✓ required |
| `vpi_register_cb(cbAfterDelay)` | Icarus | No VPI lock needed | ✓ Icarus thread only |
| `state.analog_event_pending` read | Icarus | volatile, no lock | ✓ |
| `state.analog_event_pending` clear | Icarus | No lock (single writer after unlock) | ✓ |
| `vpi_put_value()` in callback | Icarus | No lock | ✓ VPI owns signals |
| `update_exposed_reals()` | Icarus | No lock (SPICE paused) | ✓ |
| `cfg.analog_events[]` in hot path | NGSpice | Held | ✓ read-only after startup |
| `new/delete AEPayload` | Both (alloc Icarus, free Icarus) | Heap | ✓ |

---

## Backward compatibility

- `cfg.analog_events` is empty by default.
- `evaluate_sentinels()` early-returns immediately when the vector is empty.
- The lookahead Δ block in `ensure_spice_sync` short-circuits to `t_target = t_now`
  when `cfg.analog_events.empty()` — exactly the original gate behaviour.
- `spice_min_dt` measurement in `ng_send_data` adds two assignments per call
  (negligible overhead, only active until first positive dt observed).
- Zero changes to the semaphore ordering for the no-event path.
