//TODO: - do something with continious assignments of analog signals to variables in verilog sim. !!!


//TODO: use something instead of hardcoded 16,64,128,256

//TODO: remove "force aoutput file ascii format", let testbench itself decide on it  

//TODO: rework spice control from icarus as "running by chunk" presize method
// Use NGSpice's ngSpice_Command("tran ...") to drive simulation in chunks. You can issue tran c
//ommands interactively between handshakes. Each time Icarus hits a LATCH, you run ngSpice_Command("tran 10p 20n uic")
// to advance SPICE exactly 20ns, wait for it to complete, then return the voltage. This is truly deltaT-controlled.
// The downside is ngSpice_Command is synchronous in some builds and async in others, and "resume from where we left off"
// requires careful use of the uic flag and possibly ngSpice_Command("resume") semantics
// %G—%@ which are not well-documented and buggy in some ngspice versions.


//TODO: more relieable diagnostics if analog signal requested by verilot is not found, may be even stop ngspice sim.?
 

//TODO: verify that spice time step is small enougth to be several times smaller than the shortest time delta between verilog events. Warn in previous verilog sim evemt was too recent and may be limit spice time step.



// TODO: implement reverse direction events injection from spice to icarus (say we need icarus to react to some analog signal change happined *BEFORE* currently scheduled digital event):
//When you are inside a callback (like a cbReadOnlySynch or cbValueChange), you can use the function
// vpi_get_value with the vpiTimeVar type on the simulation handle to see the current time.
// More importantly, you can use vpi_get(vpiNextSimTime, NULL) in some contexts to query when the
// next event is scheduled in the engine.
//
//However, a more common way for co-simulation "bridges" to work is to register a Next Event 
//Callback. This tells Icarus: "Don't move past the next event without letting me (the C/OSDI code
//) process the analog equations first."
//How it works technically
// 🛠️When you are inside a VPI callback (like a sync point):
//- You query vpiNextSimTime to see that the next digital event is at $10ns$.
//- Your analog solver runs and realizes a threshold is crossed at $5.001ns$.
//- You call vpi_register_cb with a delay structure set to the difference (e.g., $5.001ns$ from current time).
//- Icarus will then add this new callback to its event heap. Since $5.001 < 10$, this new event effectively becomes the "new" next event.


// File: mixed_bridge.cpp
//
// ═══════════════════════════════════════════════════════════
// HOW THE CONNECTION WORKS
// ═══════════════════════════════════════════════════════════
//
//  vvp -M . digital_sim.vvp          ← only command you run
//       │
//       │  dlopen(mixed_bridge.vpi)
//       ▼
//  mixed_bridge.vpi
//       │
//       │  vlog_startup_routines[] fires
//       │  register_tasks() called
//       │    ├─ registers $get_analog_voltage, $set_digital_output
//       │    ├─ inits pipe semaphores
//       │    └─ ngSpice_Init() ──────────────────────────────┐
//       │                                                     │
//       │                              loads libngspice.so    │
//       │                              passes callbacks:      │
//       │                                ng_send_char         │
//       │                                ng_send_data  ◄──────┤
//       │                                ng_send_stat         │
//       │                                ng_send_init_data    │
//       │                              spawns NGSpice thread  │
//       │                                                     │
//  Icarus simulation runs                                     │
//       │                              NGSpice thread:        │
//       │  ANY always block, any time  reads netlist          │
//       │  $get_analog_voltage(idx) ───► ng_send_data() fires │
//       │    [1st call at new $time]    fills analog_voltages │
//       │    arm gate (target=$time) ──► SPICE runs to target │
//       │    pipesem_wait(analog_done) ◄─ pipesem_post(done) │
//       │    update_exposed_reals()      (NGSpice now paused) │
//       │    flush_dac_alters() ──────► ngSpice_Command(alter)│
//       │    AUTO-post(digital_done) ──► pipesem_wait(dig)   │
//       │    return analog_voltages[idx] NGSpice continues    │
//       │                                                     │
//       │  [optional — only if DAC bits changed]              │
//       │  $set_digital_output(i, v) — stores digital_outputs │
//       │  $commit_digital_outputs() — sets dac_dirty flag    │
//       │    [no semaphore — SPICE already running]           │
//       │    [alters applied at next ng_send_data, ~10ps]     │
//       │                                                     │
//       │  ── OR use config-driven auto-capture ──            │
//       │  watch_digital_N = verilog_path -> spice_source     │
//       │  Bridge registers cbValueChange at sim start.       │
//       │  On signal change → on_watch_digital_change() fires │
//       │    (Icarus thread, active region)                   │
//       │    reads new value, sets digital_outputs[N]+dirty   │
//       │    NO semaphore, NO blocking — safe in any context  │
//       │  ng_send_data picks up dac_dirty at next handshake  │
//       │    and runs alter — identical to $commit path       │
//       │  Verilog needs NO $set_digital_output/$commit calls │
//       │                                                     │
//       │  ── SPICE→Verilog analog real expose ──             │
//       │  expose_analog_N = spice_name -> tb.dut.real_var    │
//       │  cbReadWriteSynch pump fires every Icarus timestep: │
//       │    pipesem_wait(analog_done)                        │
//       │    update_exposed_reals() — Icarus thread —         │
//       │    vpi_put_value(tb.dut.real_var, V)                │
//       │    pipesem_post(digital_done)                       │
//       │  No generated .v file. Single compile always works. │
//       │  $get_analog_voltage optional — purely reads value  │
//       ▼                                                     │
//  Icarus continues, SPICE runs concurrently                  │
//
// NOTE: libngspice.so must be the SHARED-LIBRARY build:
//   ./configure --with-ngshared && make && sudo make install
// The standalone `ngspice` binary does NOT export ngSpice_Init.
//
// Compile (single line, no backslashes):
//   g++ -shared -fPIC -L/usr/local/lib -Wall -Wextra -g -O2 -I/usr/local/include/iverilog -I./ngspice/src/include/ngspice/ -lveriuser -lvpi -lngspice mixed_bridge.cpp -o mixed_bridge.vpi

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <cmath>       // std::tanh for apply_saturation()
#include <float.h>   // DBL_MAX — used as "gate disarmed" sentinel in t_icarus_target
#include <string.h>
#include <unistd.h>
#include <pthread.h>

// C++14 — outside extern "C"
#include <string>
#include <unordered_map>
#include <vector>
#include <fstream>
#include <map>
#include <set>
#include <algorithm>
#include <cctype>
#include <limits>   // std::numeric_limits (NaN sentinel)
#include <cstdint>  // uint64_t
#include <stdarg.h>  // va_list bridge_fatal

#include "vpi_user.h"
#include "sharedspice.h"   // declares ngSpice_Init, ngSpice_Command, etc.

// ═════════════════════════════════════════════════════════════
// DEBUG — compile with -DDBG_BRIDGE=0 to silence
// ═════════════════════════════════════════════════════════════
#ifndef DBG_BRIDGE
#define DBG_BRIDGE 1
#endif
#define DBG(fmt, ...) do { if (DBG_BRIDGE) { \
      fprintf(stderr, "[bridge dbg] %s():%d " fmt "\n", __FUNCTION__, __LINE__, ##__VA_ARGS__); \
    fflush(stderr); } } while(0)

// INFO: always-on diagnostic (not gated by DBG_BRIDGE)
#define INFO(fmt, ...) do { \
    fprintf(stderr, "[bridge] " fmt "\n", ##__VA_ARGS__); \
    fflush(stderr); } while(0)

// ═════════════════════════════════════════════════════════════
// CONFIG  (loaded from mixed_bridge.cfg at startup)
// Format: key = value   # comments allowed
//
// ── Netlist ──────────────────────────────────────────────────
//   netlist = ota_analog.sp
//
// ── Named voltage references (symbol table) ──────────────────
//   vref   = 1.8         ← always required; default logic-1 drive voltage
//   vrefHi = 3.3         ← optional; any valid identifier name
//   vdd    = 1.8         ← optional; can be referenced in sat= and V=
//   (add as many as the design needs)
//
// ── watch_digital_N ──────────────────────────────────────────
//   watch_digital_N = <verilog_path> -> <spice_vsource>  [| V=<ref_or_literal>]
//
//   V=  voltage driven onto <spice_vsource> when the Verilog bit is 1.
//       Logic 0 always drives 0 V.  Default: vref.
//       Value may be a named reference (e.g. V=vrefHi) or a literal (e.g. V=3.3).
//   Example:
//     watch_digital_0  = tb.dut.sar_bits[7] -> Vbit_p7          # V=vref (1.8V)
//     watch_digital_9  = tb.dut.io_pad      -> Vpad | V=vrefHi  # V=3.3V
//
// ── expose_analog_N ──────────────────────────────────────────
//   expose_analog_N = <spice_signal> -> <verilog_hier_path>  [| sat=<lo>,<hi> [soft]]
//
//   By default (no attributes) the raw SPICE value is injected unchanged.
//   Gain, offset, inversion are best handled in Verilog arithmetic after injection.
//
//   sat=lo,hi        hard clamp:           val<lo→lo, val>hi→hi
//   sat=lo,hi  soft  tanh soft-saturation: maps (−∞,+∞) smoothly into (lo,hi)
//              (use 'soft' when the SPICE node is unbounded, e.g. an ideal OTA output)
//
//   lo and hi may be named references or literals:
//     expose_analog_0 = outp -> tb.dut.Vout_plus   | sat=0,vref  soft
//     expose_analog_3 = dac_p -> tb.dut.VdacP       | sat=0,vref
//     expose_analog_2 = inp   -> tb.dut.Vin_analog                    # raw
//
// ── Deprecated keys (produce a warning, then are ignored) ────
//   supply_voltage     → use a named voltage + sat= instead
//   analog_display_gain → use sat=lo,hi soft on each expose_analog line
// ═════════════════════════════════════════════════════════════

// One watched Verilog→SPICE mapping (digital: Verilog bit → NGSpice vsource)
struct WatchEntry {
    std::string verilog_path;   // hierarchical name passed to vpi_handle_by_name
    std::string spice_source;   // NGSpice vsource to alter (e.g. "Vbit_p7")
    int         slot;           // index into state.digital_outputs[] (= watch_digital_N key)
    vpiHandle   handle;         // filled at cbStartOfSimulation
    double      v_high = -1.0; // voltage for logic-1 alter; -1 = use cfg.vref (resolved at parse)
    bool        is_real = false; // true if Verilog signal is vpiRealVar (type 47)
                                 // In this mode the raw real value is injected directly as
                                 // the alter voltage — no 0/v_high binary mapping.
};

// When Icarus refuses cbValueChange on vpiRegBit (type=49), we fall back to watching
// the PARENT vpiReg with one shared callback that extracts all mapped bits.
// One ParentRegWatcher is created per unique parent register that has at least one
// bit-select entry whose individual cbValueChange registration failed.
struct BitMapping {
    int slot;       // digital_outputs[] index
    int bit_index;  // which bit of the parent register (0 = LSB)
};
struct ParentRegWatcher {
    std::string     parent_path;  // for logging
    vpiHandle       parent_h;     // the vpiReg handle
    std::vector<BitMapping> bits; // slot→bit mappings under this register
};
// Global storage — must outlive the simulation (static duration).
static std::vector<ParentRegWatcher> g_parent_reg_watchers;

// One analog SPICE→Verilog real exposure (analog: NGSpice vector → Verilog real)
//
// Config key:  expose_analog_N = <spice_signal> -> <full.hierarchical.path>
//   spice_signal:       NGSpice node name as it appears in sig_map, e.g. "outp"
//   full.hierarchical.path: full VPI path to an existing `real` in the design,
//                       e.g. "tb_mixed.dut.Vout_plus"
//
// The target real must already be declared in the Verilog design.
// No generated .v file is produced or needed — single iverilog compile always works.
// Values are injected into existing Verilog reals by update_exposed_reals(),
// called from $get_analog_voltage at each new Icarus timestep.
struct ExposeEntry {
    std::string spice_name;    // e.g. "outp" — matched case-insensitively vs sig_map
    std::string verilog_name;  // full VPI path, e.g. "tb_mixed.dut.Vout_plus"
    int         spice_idx;     // filled at ng_send_init_data time; -1 = not found yet
    vpiHandle   handle;        // filled at cbStartOfSimulation; nullptr = not found
    bool        is_hierarchical  = false;  // always true (kept for cfg validation log)

    // Saturation / clamping applied before injecting into Verilog real.
    // Default (sat_enabled=false): raw SPICE value passed through unchanged.
    //   sat=lo,hi        → hard clamp  val<lo→lo, val>hi→hi
    //   sat=lo,hi  soft  → tanh soft-saturation centred on (lo+hi)/2, scale=(hi-lo)/2
    //                       maps (−∞,+∞) smoothly into (lo,hi)
    // lo and hi are resolved from named references (or literals) at parse time.
    bool   sat_enabled = false;
    bool   sat_soft    = false;
    double sat_lo      = 0.0;
    double sat_hi      = 1.8;
};


// ═══════════════════════════════════════════════════════════
// ANALOG EVENT SENTINELS  (analog_event_N in mixed_bridge.cfg)
//
// Supported types:
//   duration <node> above|below <level> [for <T>] [energy <E>]
//   threshold <node> rising|falling|both <level>  [| hysteresis=<V>]
//   window    <node> <lo> <hi>
//   peak      <node> [max|min]
//
// Node expressions: "outp"  "diff(outp,outm)"  "abs(outp)"
//
// Attributes: time_var= id_var= label= hysteresis= reset=yes|no
// ═══════════════════════════════════════════════════════════

struct AnalogEventEntry {
    int         id    = -1;
    std::string label;

    enum class Type { THRESHOLD, WINDOW, DURATION, PEAK } type = Type::DURATION;

    // Node resolution
    std::string node_expr;           // raw string from cfg ("diff(outp,outm)" etc.)
    std::string node_a;              // primary signal name (lower-cased)
    std::string node_b;              // secondary for diff()
    bool        node_is_diff = false;
    bool        node_is_abs  = false;
    int         spice_idx_a  = -1;   // filled at ng_send_init_data
    int         spice_idx_b  = -1;

    // THRESHOLD
    double      threshold  = 0.0;
    enum class Edge { RISING, FALLING, BOTH } edge = Edge::BOTH;
    double      hysteresis = 0.0;
    double      prev_value = std::numeric_limits<double>::quiet_NaN(); // NaN=first call
    bool        armed      = true;

    // WINDOW
    double      win_lo    = 0.0;
    double      win_hi    = 1.8;
    bool        in_window = true;
    bool        win_first = true;

    // DURATION  — C++ trapezoidal accumulator
    double      dur_level         = 0.0;
    bool        dur_above         = true;
    double      dur_hold          = 0.0;   // seconds; 0 = ignore
    double      dur_energy        = 0.0;   // volt-seconds; 0 = ignore
    bool        dur_reset_on_exit = true;
    double      dur_accum_time    = 0.0;
    double      dur_accum_energy  = 0.0;
    double      dur_prev_t        = -1.0;  // -1 = first call, skip dt
    double      dur_prev_v        = 0.0;

    // PEAK
    enum class PeakMode { ANY, MAX, MIN } peak_mode = PeakMode::ANY;
    double      peak_prev_v    = std::numeric_limits<double>::quiet_NaN();
    double      peak_prev_dvdt = 0.0;
    bool        peak_first     = true;

    // Actions
    std::string verilog_time_var;    // write T_event (s) into this Verilog `real`
    vpiHandle   verilog_time_h  = nullptr;
    std::string verilog_id_var;      // write event id into this Verilog `integer`
    vpiHandle   verilog_id_h    = nullptr;

    // Per-lookahead-window dedup
    bool        fired_this_window = false;
};

struct BridgeConfig {
    std::string netlist = "ota_analog.sp";

    // Named voltage references — symbol table resolved at parse time.
    //   vref   = 1.8        (always present; default if not set)
    //   vrefHi = 3.3        (user-defined; any identifier)
    // Used by:
    //   watch_digital_N  | V=<name_or_literal>   → logic-1 alter voltage
    //   expose_analog_N  | sat=<lo>,<hi>          → lo/hi may be names or literals
    // "vref" is always the primary reference (required).
    std::map<std::string,double> named_voltages;  // name → resolved double
    double vref = 1.8;  // shortcut — always equals named_voltages["vref"]

    // digital output index → NGSpice voltage source name to alter
    // std::map keeps keys in numeric order for predictable printout
    std::map<int,std::string> digital_sources;
    // Config-driven cbValueChange watchers — filled from watch_digital_N keys.
    // When non-empty, Verilog does NOT need $set_digital_output / $commit.
    std::vector<WatchEntry> watch_entries;
    // Analog SPICE→Verilog real exposures — filled from expose_analog_N keys.
    // Values injected autonomously by update_exposed_reals() into existing design reals.
    std::vector<ExposeEntry> expose_entries;
    // True if netlist contains a ".control" block (detected at cfg_load time).
    bool has_control_block = false;
    std::vector<AnalogEventEntry> analog_events;  // from analog_event_N cfg keys
};
static BridgeConfig cfg;

static void print_logo(void){

  fprintf(stdout,"MixFighter co-simultion bridge."
	  "Powered by: Icarus Verilog version 13.0 (devel) (v12_0) & ngspice-45+ \n\n");

  fprintf(stdout,
	  "                  ANALOG SIGNAL (I/V)         DIGITAL SIGNAL (0/1)          \n"
	  "                  ___           ___  * *     ______       ______            \n"
	  "               .~    ~.       .~   *.    *  |      |     |      |           \n"
	  "             /          \    /   *   \_____*|      |_____|      |____       \n"
	  "            |            \  /   *     /     |*     |     |      |    \     \n"
	  "            \             \/   *     /      ##################  |     \    \n"
	  "             \                *     /     ######################|      \   \n"
	  "              \              *     /     ########################       \  \n"
	  "               \            *     |      ####                ####        | \n"
	  "                \          *      |      ####      ####      ####        | \n"
	  "                 \        *       |      ####      ####      ####        | \n"
	  "         ---------)      *        |      ####      ####      ####        | \n"
	  "                 /      *         |      ########################        | \n"
	  "                /      *          |      ########################        | \n"
	  "               /      *           |      ####                ####        | \n"
	  "              /      *             \     ####                ####        | \n"
	  "             /      *               \     ######################|        / \n"
	  "            /      *      /\         \      ##################  |       /  \n"
	  "            |     *      /  \         \______|____|______|______|______/   \n"
	  "       *     \  *       /    \       /|      |    |      |      |      |    \n"
	  "         *    *~.____.~      ~.____.~ |______|    |______|      |______|    \n"
	  "           **                                                               \n"
	  "                    M  I  X  E  D       S  I  G  N  A  L  I  N  G           \n"
	  "                                    2026.0307                                  \n"
	  "MM    MM  iiii  xx    xx  FFFFFF  iiii   gggggg  hh  hh  tttttt  eeeeee  rrrrr \n"
	  "MMM  MMM   ii    xx  xx   FF       ii   gg       hh  hh    tt    ee      rr  rr \n"
	  "MM MM MM   ii     xxxx    FFFF     ii   gg  ggg  hhhhhh    tt    eeee    rrrrr \n"
	  "MM    MM   ii     xxxx    FF       ii   gg   gg  hh  hh    tt    ee      rr rr \n"
	  "MM    MM  iiii   xx  xx   FF      iiii   gggggg  hh  hh    tt    eeeeee  rr  rr \n"
	  );

  fflush(stdout);
}


static void cfg_trim(std::string &s) {
    auto ns = [](unsigned char c){ return !std::isspace(c); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), ns));
    s.erase(std::find_if(s.rbegin(), s.rend(), ns).base(), s.end());
}

// ── cfg helper: resolve a value token that may be a named ref or a literal ──
// Returns true and sets *out on success.  Logs a warning and returns false on failure.
static bool cfg_resolve_voltage(const std::string &tok, const char *context,
                                double *out) {
    // Try named reference first
    auto it = cfg.named_voltages.find(tok);
    if (it != cfg.named_voltages.end()) { *out = it->second; return true; }
    // Try literal float
    try { *out = std::stod(tok); return true; }
    catch (...) {}
    fprintf(stderr, "[bridge cfg] WARNING: %s: '%s' is not a known named voltage "
            "or a valid number — skipping\\n", context, tok.c_str());
    return false;
}

// ── cfg helper: split a string on a delimiter, trim each piece ──────────────
static std::vector<std::string> cfg_split(const std::string &s, char delim) {
    std::vector<std::string> parts;
    std::string cur;
    for (char c : s) {
        if (c == delim) { cfg_trim(cur); parts.push_back(cur); cur.clear(); }
        else cur += c;
    }
    cfg_trim(cur);
    if (!cur.empty()) parts.push_back(cur);
    return parts;
}

// ── cfg helper: parse attribute list from the right of a '|' separator ──────
// Returns true if all attributes parsed without error.
// Supported for watch_digital: V=<ref_or_literal>
// Supported for expose_analog: sat=<lo>,<hi>  [soft]
static bool cfg_parse_watch_attrs(const std::string &attrs, WatchEntry &we) {
    for (auto &tok : cfg_split(attrs, ' ')) {
        if (tok.empty()) continue;
        if (tok.rfind("V=", 0) == 0) {
            double v;
            if (!cfg_resolve_voltage(tok.substr(2), "watch_digital V=", &v)) return false;
            we.v_high = v;
        } else {
            fprintf(stderr, "[bridge cfg] WARNING: watch_digital: unknown attribute '%s' — ignored\\n",
                    tok.c_str());
        }
    }
    return true;
}

static bool cfg_parse_expose_attrs(const std::string &attrs, ExposeEntry &ee) {
    bool saw_soft = false;
    bool saw_sat  = false;
    double lo = 0.0, hi = 0.0;
    for (auto &tok : cfg_split(attrs, ' ')) {
        if (tok.empty()) continue;
        if (tok == "soft") {
            saw_soft = true;
        } else if (tok.rfind("sat=", 0) == 0) {
            // sat=lo,hi
            auto parts = cfg_split(tok.substr(4), ',');
            if (parts.size() != 2) {
                fprintf(stderr, "[bridge cfg] WARNING: expose_analog: sat= needs two values "
                        "like sat=0,vref — got '%s'\\n", tok.c_str());
                return false;
            }
            if (!cfg_resolve_voltage(parts[0], "expose_analog sat= lo", &lo)) return false;
            if (!cfg_resolve_voltage(parts[1], "expose_analog sat= hi", &hi)) return false;
            if (lo >= hi) {
                fprintf(stderr, "[bridge cfg] WARNING: expose_analog: sat= lo (%.4g) >= hi (%.4g) "
                        "— that makes no sense, skipping\\n", lo, hi);
                return false;
            }
            saw_sat = true;
        } else {
            fprintf(stderr, "[bridge cfg] WARNING: expose_analog: unknown attribute '%s' — ignored\\n",
                    tok.c_str());
        }
    }
    if (saw_sat) {
        ee.sat_enabled = true;
        ee.sat_lo      = lo;
        ee.sat_hi      = hi;
        ee.sat_soft    = saw_soft;
    } else if (saw_soft) {
        fprintf(stderr, "[bridge cfg] WARNING: expose_analog: 'soft' without 'sat=' has no effect\\n");
    }
    return true;
}

static void cfg_load(const char *path) {
    // Seed the symbol table with the default vref so references to "vref" work
    // even if the user never writes "vref = ..." in the cfg.
    cfg.named_voltages["vref"] = cfg.vref;

    std::ifstream f(path);
    if (!f.is_open()) {
        fprintf(stderr, "[bridge cfg] '%s' not found — using defaults\\n", path);
        return;
    }
    std::string line; int lineno = 0;
    while (std::getline(f, line)) {
        ++lineno;
        auto h = line.find('#'); if (h != std::string::npos) line.erase(h);
        cfg_trim(line); if (line.empty()) continue;
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0,eq), v = line.substr(eq+1);
        cfg_trim(k); cfg_trim(v);

        // ── Signal-line keys: watch_digital_N, expose_analog_N ──────────
        // Parsed before the scalar fall-through below so we don't accidentally
        // misparse "watch_digital_0 = ... V=vref" as a named-voltage definition.

        if (k.rfind("digital_out_", 0) == 0) {
            std::string num = k.substr(12);
            num = num.substr(0, num.find('_'));
            try { int i=std::stoi(num); if(i>=0&&i<16) cfg.digital_sources[i]=v; }
            catch(...) {}
            continue;
        }

        if (k.rfind("watch_digital_", 0) == 0) {
            std::string num = k.substr(14);
            int slot = -1;
            try { slot = std::stoi(num); } catch(...) {}
            if (slot < 0 || slot >= 64) {
                fprintf(stderr, "[bridge cfg] WARNING: invalid watch_digital index '%s'\\n",
                        num.c_str());
                continue;
            }
            // Split on optional " | " attribute separator first
            std::string routing = v, attrs;
            auto pipe = v.find(" | ");
            if (pipe != std::string::npos) {
                routing = v.substr(0, pipe); cfg_trim(routing);
                attrs   = v.substr(pipe + 3); cfg_trim(attrs);
            }
            // Split routing on " -> "
            auto arrow = routing.find(" -> ");
            if (arrow == std::string::npos) {
                fprintf(stderr, "[bridge cfg] WARNING: watch_digital_%d: missing ' -> ' "
                        "separator in '%s'\\n", slot, v.c_str());
                continue;
            }
            WatchEntry we;
            we.verilog_path = routing.substr(0, arrow);
            we.spice_source = routing.substr(arrow + 4);
            we.slot         = slot;
            we.handle       = nullptr;
            we.v_high       = -1.0;  // -1 = use cfg.vref at alter time
            cfg_trim(we.verilog_path);
            cfg_trim(we.spice_source);
            if (we.verilog_path.empty() || we.spice_source.empty()) {
                fprintf(stderr, "[bridge cfg] WARNING: watch_digital_%d: empty path or "
                        "source — skipping\\n", slot);
                continue;
            }
            if (!attrs.empty()) cfg_parse_watch_attrs(attrs, we);
            // Resolve v_high=-1 to cfg.vref now that all named_voltages are being read
            // (deferred — done in the post-parse finalisation block below).
            cfg.watch_entries.push_back(we);
            continue;
        }

        if (k.rfind("expose_analog_", 0) == 0) {
            // Split on optional " | " attribute separator
            std::string routing = v, attrs;
            auto pipe = v.find(" | ");
            if (pipe != std::string::npos) {
                routing = v.substr(0, pipe); cfg_trim(routing);
                attrs   = v.substr(pipe + 3); cfg_trim(attrs);
            }
            // Split routing on " -> "
            auto arrow = routing.find(" -> ");
            if (arrow == std::string::npos) {
                fprintf(stderr, "[bridge cfg] WARNING: expose_analog: missing ' -> ' "
                        "in '%s' (expected: spice_name -> verilog_var_name)\\n", v.c_str());
                continue;
            }
            ExposeEntry ee;
            ee.spice_name   = routing.substr(0, arrow);
            ee.verilog_name = routing.substr(arrow + 4);
            ee.spice_idx    = -1;
            ee.handle       = nullptr;
            cfg_trim(ee.spice_name);
            cfg_trim(ee.verilog_name);
            ee.is_hierarchical = (ee.verilog_name.find('.') != std::string::npos);

            bool valid = !ee.verilog_name.empty() && !ee.spice_name.empty();
            if (valid && !ee.is_hierarchical) {
                for (char c : ee.verilog_name)
                    if (!isalnum((unsigned char)c) && c != '_') { valid = false; break; }
            }
            if (!valid) {
                fprintf(stderr, "[bridge cfg] WARNING: expose_analog: bad names "
                        "'%s' / '%s' — skipping\\n",
                        ee.spice_name.c_str(), ee.verilog_name.c_str());
                continue;
            }
            if (!attrs.empty()) cfg_parse_expose_attrs(attrs, ee);
            cfg.expose_entries.push_back(ee);
            continue;
        }

        // ── analog_event_N ──────────────────────────────────────────────
        if (k.rfind("analog_event_", 0) == 0) {
            int ev_id = -1;
            try { ev_id = std::stoi(k.substr(13)); } catch (...) {}
            if (ev_id < 0) {
                fprintf(stderr, "[bridge cfg] WARNING: bad analog_event key '%s'\n", k.c_str());
                continue;
            }
            std::string body = v, attrs;
            auto pipe = v.find(" | ");
            if (pipe != std::string::npos) {
                body  = v.substr(0, pipe); cfg_trim(body);
                attrs = v.substr(pipe + 3); cfg_trim(attrs);
            }
            auto toks = cfg_split(body, ' ');
            if (toks.empty()) continue;

            AnalogEventEntry ae;
            ae.id = ev_id;

            auto parse_node = [&](const std::string &expr) {
                std::string e = expr;
                std::transform(e.begin(),e.end(),e.begin(),
                    [](unsigned char c){return (char)std::tolower(c);});
                if (e.rfind("diff(",0)==0 && e.back()==')') {
                    ae.node_is_diff = true;
                    std::string inner = e.substr(5, e.size()-6);
                    auto comma = inner.find(',');
                    if (comma != std::string::npos) {
                        ae.node_a = inner.substr(0,comma); cfg_trim(ae.node_a);
                        ae.node_b = inner.substr(comma+1); cfg_trim(ae.node_b);
                    } else { ae.node_a = inner; }
                } else if (e.rfind("abs(",0)==0 && e.back()==')') {
                    ae.node_is_abs = true;
                    ae.node_a = e.substr(4, e.size()-5); cfg_trim(ae.node_a);
                } else {
                    ae.node_a = e;
                }
                ae.node_expr = expr;
            };

            auto resolve_expr = [&](const std::string &expr) -> double {
                double vv = 0.0;
                if (cfg_resolve_voltage(expr, "ae level", &vv)) return vv;
                auto star = expr.find('*');
                if (star != std::string::npos) {
                    std::string lhs = expr.substr(0,star), rhs = expr.substr(star+1);
                    cfg_trim(lhs); cfg_trim(rhs);
                    double a=0,b=0;
                    if (cfg_resolve_voltage(lhs,"ae lhs",&a) &&
                        cfg_resolve_voltage(rhs,"ae rhs",&b)) return a*b;
                }
                return 0.0;
            };

            auto parse_time = [](const std::string &s) -> double {
                double vv=0.0; try { vv=std::stod(s); } catch(...){return 0.0;}
                if (s.find("ps")!=std::string::npos) return vv*1e-12;
                if (s.find("ns")!=std::string::npos) return vv*1e-9;
                if (s.find("us")!=std::string::npos) return vv*1e-6;
                if (s.find("ms")!=std::string::npos) return vv*1e-3;
                return vv;
            };

            std::string kw = toks[0];
            std::transform(kw.begin(),kw.end(),kw.begin(),
                [](unsigned char c){return (char)std::tolower(c);});

            if (kw=="duration" && toks.size()>=4) {
                ae.type      = AnalogEventEntry::Type::DURATION;
                parse_node(toks[1]);
                ae.dur_above = (toks[2]=="above");
                ae.dur_level = resolve_expr(toks[3]);
                for (size_t i=4; i<toks.size(); ++i) {
                    if (toks[i]=="for"    && i+1<toks.size()) ae.dur_hold   = parse_time(toks[++i]);
                    else if (toks[i]=="energy" && i+1<toks.size())
                        try { ae.dur_energy = std::stod(toks[++i]); } catch(...) {}
                }
            } else if (kw=="threshold" && toks.size()>=4) {
                ae.type = AnalogEventEntry::Type::THRESHOLD;
                parse_node(toks[1]);
                std::string es = toks[2];
                ae.edge = (es=="rising")  ? AnalogEventEntry::Edge::RISING
                        : (es=="falling") ? AnalogEventEntry::Edge::FALLING
                                          : AnalogEventEntry::Edge::BOTH;
                ae.threshold = resolve_expr(toks[3]);
            } else if (kw=="window" && toks.size()>=4) {
                ae.type   = AnalogEventEntry::Type::WINDOW;
                parse_node(toks[1]);
                ae.win_lo = resolve_expr(toks[2]);
                ae.win_hi = resolve_expr(toks[3]);
            } else if (kw=="peak" && toks.size()>=2) {
                ae.type = AnalogEventEntry::Type::PEAK;
                parse_node(toks[1]);
                if (toks.size()>=3) {
                    std::string pm=toks[2];
                    ae.peak_mode = (pm=="max") ? AnalogEventEntry::PeakMode::MAX
                                 : (pm=="min") ? AnalogEventEntry::PeakMode::MIN
                                               : AnalogEventEntry::PeakMode::ANY;
                }
            } else {
                fprintf(stderr, "[bridge cfg] WARNING: unknown analog_event body: '%s'\n",
                        body.c_str());
                continue;
            }

            for (auto &tok : cfg_split(attrs,' ')) {
                if (tok.empty()) continue;
                if (tok.rfind("time_var=",0)==0) ae.verilog_time_var = tok.substr(9);
                else if (tok.rfind("id_var=",0)==0) ae.verilog_id_var  = tok.substr(7);
                else if (tok.rfind("label=",0)==0)  ae.label           = tok.substr(6);
                else if (tok.rfind("hysteresis=",0)==0)
                    try { ae.hysteresis = std::stod(tok.substr(11)); } catch(...) {}
                else if (tok.rfind("reset=",0)==0)
                    ae.dur_reset_on_exit = (tok.substr(6)!="no");
            }
            if (ae.label.empty()) ae.label = "event_" + std::to_string(ev_id);
            cfg.analog_events.push_back(ae);
            fprintf(stderr, "[bridge cfg]   analog_event_%d: %s node='%s'",
                    ev_id, kw.c_str(), ae.node_expr.c_str());
            if (ae.type==AnalogEventEntry::Type::DURATION)
                fprintf(stderr, "  level=%.4g  hold=%.3gs  energy=%.3g",
                        ae.dur_level, ae.dur_hold, ae.dur_energy);
            fprintf(stderr, "\n");
            continue;
        }

        if (k == "analog_steps_per_latch") {
            fprintf(stderr, "[bridge cfg] WARNING: 'analog_steps_per_latch' is "
                    "no longer supported. Remove this key.\\n");
            continue;
        }
        if (k == "analog_display_gain") {
            fprintf(stderr, "[bridge cfg] WARNING: 'analog_display_gain' is "
                    "no longer supported. Use 'sat=lo,hi [soft]' on each "
                    "expose_analog line instead.\\n");
            continue;
        }
        if (k == "supply_voltage") {
            fprintf(stderr, "[bridge cfg] WARNING: 'supply_voltage' is "
                    "no longer supported. Define a named voltage (e.g. 'vdd = 1.8') "
                    "and use sat=0,vdd on expose_analog lines instead.\\n");
            continue;
        }

        // ── Scalar keys (named voltages and netlist path) ────────────────
        // Any key that looks like an identifier with a float value is stored
        // as a named voltage reference.  "netlist" is the only non-voltage scalar.
        if (k == "netlist") {
            cfg.netlist = v;
            continue;
        }

        // Everything else is treated as a named voltage reference.
        // This covers "vref", "vrefHi", "vdd", "vio", etc.
        // Validation: key must be a valid C identifier (letters, digits, underscore).
        bool id_ok = !k.empty() && (std::isalpha((unsigned char)k[0]) || k[0]=='_');
        for (char c : k) if (!std::isalnum((unsigned char)c) && c!='_') { id_ok=false; break; }
        if (!id_ok) {
            fprintf(stderr, "[bridge cfg] WARNING: line %d: unrecognised key '%s' — ignored\\n",
                    lineno, k.c_str());
            continue;
        }
        double dv = 0.0;
        try { dv = std::stod(v); }
        catch (...) {
            fprintf(stderr, "[bridge cfg] WARNING: line %d: '%s = %s': value is not "
                    "a number — ignored\\n", lineno, k.c_str(), v.c_str());
            continue;
        }
        cfg.named_voltages[k] = dv;
        if (k == "vref") cfg.vref = dv;  // keep shortcut in sync
        fprintf(stderr, "[bridge cfg]   named voltage: %s = %.4g V\\n", k.c_str(), dv);
    }

    // ── Post-parse: resolve deferred v_high=-1 to cfg.vref ───────────────
    // (v_high=-1 means "use vref", set at parse time before all named_voltages
    //  might have been defined — resolve now that the full file has been read.)
    for (auto &we : cfg.watch_entries) {
        if (we.v_high < 0.0) we.v_high = cfg.vref;
    }

    // ── Validation ────────────────────────────────────────────
    {
        std::ifstream chk(cfg.netlist);
        if (!chk.is_open())
            fprintf(stderr, "[bridge cfg] WARNING: netlist '%s' not found "
                    "(will fail at runtime)\\n", cfg.netlist.c_str());
    }
    // Scan netlist for ".control" block
    {
        std::ifstream nl(cfg.netlist);
        std::string nl_line;
        while (std::getline(nl, nl_line)) {
            size_t s = nl_line.find_first_not_of(" \\t");
            std::string lo = (s != std::string::npos) ? nl_line.substr(s) : "";
            for (auto &ch : lo) ch = (char)std::tolower((unsigned char)ch);
            if (lo.rfind(".control", 0) == 0) { cfg.has_control_block = true; break; }
        }
        if (cfg.has_control_block)
            fprintf(stderr, "[bridge cfg] .control block detected"
                    " -- bridge will set co_sim so .control skips its quit\\n");
    }
    if (cfg.digital_sources.empty() && cfg.watch_entries.empty())
        fprintf(stderr, "[bridge cfg] WARNING: no digital_out_N_source or watch_digital_N "
                "keys — DAC pushback disabled\\n");

    // ── Summary printout ─────────────────────────────────────────────────
    fprintf(stderr, "[bridge cfg] netlist=%s  vref=%.3g V\\n",
            cfg.netlist.c_str(), cfg.vref);
    for (auto &kv : cfg.named_voltages)
        if (kv.first != "vref")  // vref already printed above
            fprintf(stderr, "[bridge cfg]   %s = %.4g V\\n", kv.first.c_str(), kv.second);
    for (auto &kv : cfg.digital_sources)
        fprintf(stderr, "[bridge cfg]   digital_out_%d_source = %s\\n",
                kv.first, kv.second.c_str());
    for (auto &we : cfg.watch_entries) {
        fprintf(stderr, "[bridge cfg]   watch_digital_%d: '%s' -> alter %s  V_high=%.3g V\\n",
                we.slot, we.verilog_path.c_str(), we.spice_source.c_str(), we.v_high);
    }
    for (auto &ee : cfg.expose_entries) {
        if (ee.sat_enabled)
            fprintf(stderr, "[bridge cfg]   expose_analog: spice '%s' -> %s  sat=[%.3g,%.3g]%s\\n",
                    ee.spice_name.c_str(), ee.verilog_name.c_str(),
                    ee.sat_lo, ee.sat_hi, ee.sat_soft ? " soft" : " hard");
        else
            fprintf(stderr, "[bridge cfg]   expose_analog: spice '%s' -> %s  (raw, no sat)\\n",
                    ee.spice_name.c_str(), ee.verilog_name.c_str());
    }
}

// ═════════════════════════════════════════════════════════════
// SIGNAL MAP  — built once from ng_send_init_data() callback
//
// NGSpice sends pvecinfoall after "run", with vecinfo structs
// in .save order.  We index them by position and by name.
//
// Verilog API exposed:
//   $analog_sig_count()          → integer
//   $analog_sig_name(index)      → reg[255:0] packed string
//   $analog_sig_index("v(outp)") → integer (-1 = not found)
//
// Unit inference:
//   NGSpice pvecinfo has no explicit unit field.  Units are inferred
//   from naming conventions that NGSpice always follows:
//     scale vector (is_scale == true)  → TIME   (seconds)
//     name ends in "#branch"           → CURRENT (amperes)
//     everything else in .tran         → VOLTAGE (volts)
//   This is important because the bridge stores all values in
//   analog_voltages[] — a current exposed as a Verilog real would
//   be meaningless without knowing it's amps, not volts.
//   The unit is logged and a WARNING is emitted if a #branch vector
//   is routed to expose_analog.
// ═════════════════════════════════════════════════════════════

enum class VecUnit { VOLTAGE, CURRENT, TIME, OTHER };

// Infer unit from name only (is_scale not available at build() time).
// TIME entries are corrected in ng_send_data when is_scale is observed.
static inline VecUnit unit_of_name(const std::string &name) {
    const char *suffix = "#branch";
    if (name.size() > 7 &&
        name.compare(name.size()-7, 7, suffix) == 0)
        return VecUnit::CURRENT;
    return VecUnit::VOLTAGE;
}
static inline const char *unit_str(VecUnit u) {
    switch (u) {
        case VecUnit::VOLTAGE: return "V";
        case VecUnit::CURRENT: return "A";
        case VecUnit::TIME:    return "s";
        default:               return "?";
    }
}

struct SigMap {
    std::vector<std::string>             names;    // index → name
    std::vector<VecUnit>                 units;    // index → V / A / s
    std::unordered_map<std::string,int>  by_name;  // name  → index
    bool ready = false;

    void build(pvecinfoall iv) {
        names.clear(); by_name.clear(); units.clear();
        if (!iv) return;
        int n = iv->veccount;
        names.resize(n);
        units.resize(n, VecUnit::VOLTAGE);
        for (int i = 0; i < n; i++) {
            if (!iv->vecs[i]) continue;
            std::string nm = iv->vecs[i]->vecname ? iv->vecs[i]->vecname : "";
            std::transform(nm.begin(),nm.end(),nm.begin(),
                           [](unsigned char c){return std::tolower(c);});
            names[i]   = nm;
            units[i]   = unit_of_name(nm);  // TIME refined below in ng_send_data
            by_name[nm]= i;
        }
        ready = true;
        fprintf(stderr, "[bridge sigmap] %d vectors:\n", n);
        for (int i=0;i<(int)names.size();i++)
            fprintf(stderr, "[bridge sigmap]   [%2d] %-28s  %s\n",
                    i, names[i].c_str(), unit_str(units[i]));

        if (names.empty())
            fprintf(stderr, "[bridge sigmap] WARNING: no vectors in sig_map "
                    "— check that netlist has .save directives or .probe lines\n");
    }

    int index_of(const std::string &raw) const {
        // Normalise to lowercase
        std::string nm = raw;
        std::transform(nm.begin(), nm.end(), nm.begin(),
                       [](unsigned char c){ return std::tolower(c); });

        // Direct lookup first
        auto it = by_name.find(nm);
        if (it != by_name.end()) return it->second;

        // Try stripping v(...) wrapper: "v(outp)" → "outp"
        if (nm.size() > 3 && nm[0] == 'v' && nm[1] == '(' && nm.back() == ')') {
            std::string bare = nm.substr(2, nm.size() - 3);
            auto it2 = by_name.find(bare);
            if (it2 != by_name.end()) {
                fprintf(stderr, "[bridge sigmap] note: '%s' matched as bare name '%s'\n",
                        raw.c_str(), bare.c_str());
                return it2->second;
            }
        }
        // Try adding v(...) wrapper: "outp" → "v(outp)"
        {
            std::string wrapped = std::string("v(") + nm + ")";
            auto it3 = by_name.find(wrapped);
            if (it3 != by_name.end()) {
                fprintf(stderr, "[bridge sigmap] note: '%s' matched as wrapped name '%s'\n",
                        raw.c_str(), wrapped.c_str());
                return it3->second;
            }
        }
        return -1;
    }
};
static SigMap sig_map;

// ─────────────────────────────────────────────────────────
// apply_saturation(val, ee)
//
// Applies the per-entry saturation policy declared in the cfg:
//
//   sat_enabled=false  →  raw pass-through (default)
//   sat_enabled=true, sat_soft=false  →  hard clamp to [sat_lo, sat_hi]
//   sat_enabled=true, sat_soft=true   →  tanh soft-saturation:
//       vcm = (sat_lo + sat_hi) / 2
//       half = (sat_hi - sat_lo) / 2
//       result = vcm + half * tanh((val - vcm) / half)
//       Maps (−∞,+∞) smoothly into (sat_lo, sat_hi).
//       For |val - vcm| << half: linear, result ≈ val.
//       For |val - vcm| >> half: approaches sat_lo or sat_hi.
//
// Gain, offset, inversion: the caller handles these in Verilog after injection.
// Non-voltage vectors (current, time) are passed through regardless of sat.
// ─────────────────────────────────────────────────────────
static inline double apply_saturation(double val, const ExposeEntry &ee, int spice_idx) {
    //TODO: also verify time_vector_idx to NOT scale the value
    // Non-voltage vectors pass through regardless of sat settings
    if (spice_idx >= 0 && spice_idx < (int)sig_map.units.size() &&
        sig_map.units[spice_idx] != VecUnit::VOLTAGE)
        return val;

    if (!ee.sat_enabled)
        return val;  // raw pass-through

    if (!ee.sat_soft) {
        // Hard clamp
        if (val < ee.sat_lo) return ee.sat_lo;
        if (val > ee.sat_hi) return ee.sat_hi;
        return val;
    }

    // Tanh soft-saturation
    const double vcm  = (ee.sat_lo + ee.sat_hi) * 0.5;
    const double half = (ee.sat_hi - ee.sat_lo) * 0.5;
    return vcm + half * std::tanh((val - vcm) / half);
}



extern "C" {

// ─────────────────────────────────────────────────────────
// Pipe-based semaphore (avoids sem_init / libpthread / librt)
// ─────────────────────────────────────────────────────────
typedef struct { int rd, wr; } PipeSem;

static void pipesem_init(PipeSem *ps) {
    int fds[2];
    if (pipe(fds) != 0) { perror("mixed_bridge: pipe"); exit(1); }
    ps->rd = fds[0];
    ps->wr = fds[1];
}
static void pipesem_post(PipeSem *ps) {
    char b = 1;
    if (write(ps->wr, &b, 1) != 1) perror("mixed_bridge: post");
}
static void pipesem_wait(PipeSem *ps) {
    char b;
    if (read(ps->rd, &b, 1) != 1) perror("mixed_bridge: wait");
}
// Non-blocking: returns 1 if token consumed, 0 if none available.
// Used by the cbReadWriteSynch autonomous pump so it doesn't stall Icarus.

// ─────────────────────────────────────────────────────────
// Shared state
// ─────────────────────────────────────────────────────────
#define NETLIST_ANALOG_VOLTAGES_MAX   4096 //max number of analog voltages acqured from spice
typedef struct {
  //TODO: make them analog_voltages/digital_outputs STL vectors
  // or other containers, take in acount vector reallocation policy
  //TODO: check analog_voltages/digital_outputs index out of range 
  //TODO: verify digital/analog signal names read from config file
    double          analog_voltages[NETLIST_ANALOG_VOLTAGES_MAX]; // NGSpice -> Icarus (up to NETLIST_ANALOG_VOLTAGES_MAX vectors)
    int             digital_outputs[16];  // Icarus -> NGSpice (binary: 0 or 1, for non-real watch entries)
    double          real_watch_voltages[64]; // Icarus -> NGSpice (real voltage, for vpiRealVar watch entries)
    double          sim_time_analog;      // current NGSpice transient time (seconds)

    // Generation counter — replaced by time-based per-timestep detection.
    // Kept as a simple incrementing counter for DBG printouts only.
    volatile int    analog_generation;   // written only by ng_send_data

    // Time-based per-timestep blocking detection.
    // last_handshake_icarus_time: the Icarus sim time (seconds) at which the most
    // recent blocking handshake completed.  Initialised to 0.
    // calltf compares t_icarus_now against this:
    //   t_icarus_now > last_handshake_icarus_time  → new Icarus timestep → block and request data
    //   t_icarus_now == last_handshake_icarus_time → same timestep → non-blocking array read
    // calltf sets last_handshake_icarus_time = t_icarus_now immediately after
    // pipesem_wait(analog_done) returns (Icarus thread, before digital_done is posted).
    // This replaces the old analog_gen_seen / analog_generation pair, which broke when
    // SPICE was held at DBL_MAX (generation never incremented → all calls appeared non-blocking).
    double          last_handshake_icarus_time;  // seconds; 0 = no handshake yet

    // Auto time-alignment state — Option A: dynamic per-LATCH step.
    //
    // On every blocking $get_analog_voltage call, the calltf measures the
    // elapsed Icarus time since the previous blocking call (t_icarus_delta)
    // and writes it to state.  ng_send_data then sets:
    //   t_spice_next_hs = sim_time_analog + t_icarus_delta
    // so SPICE runs forward by exactly one Icarus inter-LATCH interval before
    // the next handshake fires.  No calibration phase, no fixed step, no
    // assumption that the LATCH period is constant — it adapts every cycle.
    //
    // tick_to_sec: conversion factor from vpiSimTime integer ticks → seconds.
    // Queried once from Icarus at cbStartOfSimulation via vpiTimePrecision.
    double          tick_to_sec;         // e.g. 1e-12 for 1ps precision
    double          disp_scale;          // multiply seconds for human-readable log output
    const char     *disp_unit;           // label matching disp_scale (e.g. "ns")
    // Synchronization:
    // Gate target: calltf writes Icarus sim time here before blocking.
    // ng_send_data holds SPICE back (return 0) until sim_time_analog >= t_icarus_target.
    // 0 = not yet set (pre-bootstrap): let first ng_send_data through unconditionally.
    double          t_icarus_target;     // seconds; written by calltf, read by ng_send_data
    double          last_armed_target;   // snapshot of t_icarus_target taken at gate-pass time,
                                         // used for SPICE CAUGHT UP printout after disarming

    // gate_master_time: the Icarus sim time (seconds) that ARMED the gate.
    // Only the call that sets t_icarus_target to a specific value (not DBL_MAX)
    // should wait on analog_done.  If another $get_analog_voltage call at the
    // SAME Icarus timestep tries to block AFTER one call already armed the gate
    // for that time, it gets the non-blocking path.
    //
    // This prevents a 500 MHz clkFast monitoring block from "stealing" the
    // handshake that was supposed to be owned by the SAR LATCH block:
    //   - clkFast fires at t=0.5ns, arms gate to t=0.5ns, blocks, gets data
    //   - last_handshake_icarus_time = 0.5ns
    //   - SAR LATCH fires at t=0.5ns (same tick): sees 0.5 == 0.5 → non-blocking
    //   - SAR LATCH never arms the gate to the SAR timestep → spice_us stays 0
    // With gate_master_time the clkFast arm at t=0.5ns is only valid for
    // monitoring — the SAR LATCH block at t=5ns will arm a new gate.
    double          gate_master_time;    // seconds; 0 = no arm yet
    // ngSpice_Command("alter ...") must be called before SPICE resumes.
    //
    // Set by:
    //   on_watch_digital_change() — when a watched Verilog signal changes
    //   $commit_digital_outputs() — legacy manual path
    //
    // Cleared and acted on by flush_dac_alters(), called on the ICARUS THREAD
    // inside get_analog_voltage_calltf, AFTER analog_done and BEFORE
    // pipesem_post(digital_done).  This guarantees SPICE sees the new DAC
    // values before it resumes — NOT one cycle late as the old ng_send_data
    // path caused.
    volatile int    dac_dirty;           // 1 = alter commands pending for ng_send_data

    // Set to 1 by end_of_sim_cb or ngspice_thread to signal shutdown
    volatile int    shutting_down;
    // Set to 1 by ng_exit when NGSpice calls it (either from .control "quit"
    // or from ngspice_thread's own ngSpice_Command("quit")).
    // ngspice_thread checks this after ngSpice_Command("source") returns to decide
    // whether to drive run/write/quit itself (flag=0) or skip them (flag=1,
    // meaning .control already did it).
    volatile int    ngspice_did_quit;

    pthread_mutex_t lock;
    PipeSem         sem_analog_done;
    PipeSem         sem_digital_done;
    // Analog event injection
    double          spice_min_dt;            // smallest observed SPICE output dt (s)
    volatile int    analog_event_pending;    // sentinel fired between Icarus events
    double          analog_event_time;       // SPICE time of the fired event
    int             analog_event_id;         // index into cfg.analog_events[]
    char            analog_event_msg[256];   // human-readable sentinel message
} SharedState;

static SharedState state;

// ─────────────────────────────────────────────────────────
// NGSpice thread
// ─────────────────────────────────────────────────────────
// ngSpice_Init() is non-blocking — it registers callbacks and
// returns immediately.  NGSpice's own event loop must be driven
// by ngSpice_Command("run") from a separate thread, otherwise
// it blocks the Icarus simulation and deadlocks on the pipes.

static pthread_t ngspice_thread;

static void *ngspice_thread_func(void *arg) {
    (void)arg;
    std::string src_cmd = "source " + cfg.netlist;
    DBG("ngspice_thread: %s", src_cmd.c_str());

    // Two lifecycle strategies, selected at cfg_load time by scanning the netlist:
    //
    // Case A — no .control block in netlist:
    //   source() parses the netlist and returns immediately.
    //   Bridge drives: set-options → run → write → quit.
    //
    // Case B — netlist HAS a .control block (cfg.has_control_block == true):
    //   source() executes the .control interpreter synchronously.
    //   .control runs: set-options / run / write.
    //   .control's "quit" is SKIPPED because "co_sim" is already defined (set below).
    //   source() returns here with NGSpice still alive.
    //   Bridge drives: write (idempotent) → quit.
    //
    // The "co_sim" variable is injected into NGSpice's variable namespace before
    // source().  The netlist .control guards quit with:
    //     if not defined(co_sim)
    //       quit
    //     end
    // Standalone "ngspice netlist.sp": co_sim absent → quit runs normally.
    // Co-sim via bridge:               co_sim present → quit skipped, source() returns cleanly.
    ngSpice_Command((char *)"set co_sim");   // inject into NGSpice variable namespace
    ngSpice_Command(const_cast<char*>(src_cmd.c_str()));

    if (!cfg.has_control_block) {
        // Case A: bridge drives the full lifecycle.
        // Set NGSpice options equivalent to what .control would have set.
        ngSpice_Command((char *)"set filetype=ascii");    // ASCII .raw (universal)
        ngSpice_Command((char *)"set wr_singlescale");    // one timescale per .raw
        ngSpice_Command((char *)"set keepopinfo");        // keep OP data after .tran
        DBG("ngspice_thread: run");
        ngSpice_Command((char *)"run");
        // "run" returns when .tran finishes naturally, or when ng_send_data
        // returns 1 (Icarus $finish fired — end_of_sim_cb set shutting_down=1).

        // If SPICE ended before Icarus $finish, wake Icarus so it can stop.
        if (!state.shutting_down) {
            fprintf(stderr, "[bridge] NGSpice transient ended — signalling Icarus to finish\n");
            fflush(stderr);
            state.shutting_down = 1;
            pipesem_post(&state.sem_analog_done);   // wake $get_analog_voltage
            pipesem_post(&state.sem_digital_done);  // safety
        }
    } else {
        // Case B: .control ran set+run+write inside "source".
        // .control's "quit" was refused (ng_exit returned 0) so no teardown yet.
        // NGSpice is still alive. We now write (idempotent) and do the real quit.
        fprintf(stderr, "[bridge] NGSpice .control completed (run+write done by netlist) — issuing final write+quit\n");
        fflush(stderr);
        if (!state.shutting_down) {
            state.shutting_down = 1;
            pipesem_post(&state.sem_analog_done);
            pipesem_post(&state.sem_digital_done);
        }
    }

    // Both cases: write .raw then quit (idempotent for Case B, primary for Case A).
    DBG("ngspice_thread: writing .raw and quitting");
    ngSpice_Command((char *)"write mixed_sim_analog.raw all");
    ngSpice_Command((char *)"quit");   // ng_exit wakes Icarus, returns 1 — clean exit
    fprintf(stderr, "[bridge] NGSpice .raw written and quit — thread exiting\n");
    fflush(stderr);

    // Final safety: guarantee shutting_down so no calltf/ng_send_data hangs.
    if (!state.shutting_down) {
        state.shutting_down = 1;
        pipesem_post(&state.sem_analog_done);
        pipesem_post(&state.sem_digital_done);
    }
    return NULL;
}

// ─────────────────────────────────────────────────────────
// NGSpice callbacks (passed to ngSpice_Init)
// ─────────────────────────────────────────────────────────

// Stdout/stderr from NGSpice
int ng_send_char(char *what, int id, void *userdata) {
    (void)id; (void)userdata;
    if (strncmp(what, "stderr", 6) == 0)
        fprintf(stderr, "[NGSpice] %s\n", what + 7);
    else
        fprintf(stdout, "[NGSpice] %s\n", what);
    return 0;
}


static int time_vector_idx = -1;

// Called at every .tran output timestep — core sync point.
int ng_send_data(pvecvaluesall vdata, int numvecs, int id, void *userdata) {
    (void)numvecs; (void)id; (void)userdata;
    DBG(">> \n");

    //DBG("www  time=%.10g  target=%.6g",state.sim_time_analog , state.t_icarus_target);


    if (!vdata || vdata->veccount < 1) return 0;




////    // vecsa[0] is always 'time' in ngspice
//    double spice_time = vdata->vecsa[0]->creal; 
// DBG("www  spice_time=%.10g  target=%.6g",spice_time , state.t_icarus_target);
#if 0
if (spice_time <= 1e-15) {               // very small epsilon
        // still fill voltages so expose_analog works during OP
        int n = numvecs > NETLIST_ANALOG_VOLTAGES_MAX ? NETLIST_ANALOG_VOLTAGES_MAX : numvecs;
        for (int i = 0; i < n; i++) {
            if (vdata->vecsa[i])
                state.analog_voltages[i] = vdata->vecsa[i]->creal;
        }
        DBG("DCOP phase (t<=0) — bypassing gate, letting NGSpice converge");
        return 0;
    }
#endif

    int n = vdata->veccount;

    // ── Skip pre-transient callbacks (before sig_map is ready) ───────────
    // NGSpice fires ng_send_data BEFORE ng_send_init_data (which builds
    // sig_map) during operating-point and initial-condition setup.
    // We must NOT handshake on these — Icarus is not expecting a token yet.
    //
    // Gate: sig_map must be ready.  We do NOT gate on veccount matching
    // expected, because NGSpice may legitimately send varying counts during
    // a transient (e.g. after an alter command or at plot boundaries).
    // Skipping on count mismatch caused ALL handshakes to be silently dropped
    // when the count differed even slightly — the root cause of spice_us=0.
    {
        int expected = (int)sig_map.names.size();
        if (!sig_map.ready) {
            DBG("ng_send_data: skip pre-sigmap (veccount=%d sig_map not ready)", n);
            return 0;
        }
        if (expected > 0 && n != expected) {
            // Log the mismatch but DO NOT skip — proceed with however many vectors
            // NGSpice sent.  Update n to the smaller of the two so we don't overrun.
            INFO("ng_send_data: veccount=%d expected=%d — proceeding with min(%d,%d)",
                 n, expected, n, expected);
            if (n > expected) n = expected;  // don't read beyond what sig_map knows
        }
    }

    // ── Copy all vectors into analog_voltages[] ────────────────────────────
    // sig_map was built from the same pvecinfoall so names[i] matches vecsa[i].
    // Store up to NETLIST_ANALOG_VOLTAGES_MAX vectors (array bound).
    pthread_mutex_lock(&state.lock);
    if (n > NETLIST_ANALOG_VOLTAGES_MAX) {
      fprintf(stderr, "[bridge] ERROR: number netlist signals (%d) exeeds  NETLIST_ANALOG_VOLTAGES_MAX==%d\n",
	      n,NETLIST_ANALOG_VOLTAGES_MAX);
      n = NETLIST_ANALOG_VOLTAGES_MAX;
    }




    state.sim_time_analog = 0.0;
    // 1. Try named time vector (most reliable)
    if (time_vector_idx >= 0 && time_vector_idx < numvecs && vdata->vecsa[time_vector_idx]) {
        state.sim_time_analog = vdata->vecsa[time_vector_idx]->creal;
	////sig_map.units[time_vector_idx] = VecUnit::TIME;
    } else {
      //TODO: analyze it's metits and may be fix is somehow
      DBG("ERROR: can't track ngspice timeflow because time vector index, trying fallback\n");
      fprintf(stderr,"ERROR: can't track ngspice timeflow because time vector index, trying fallback\n");     
      // 2. Fallback: is_scale (this method DON'T work if ngspice 4.5 calculate initial values
      //              before tran)
      // Simulation time: look for the scale vector (is_scale==true).
      // Also update sig_map.units[] for the TIME entry on first call
      // (is_scale is only visible here in pvecdatall, not in pvecinfo).
      for (int i = 0; i < n; i++) {
        if (vdata->vecsa[i] && vdata->vecsa[i]->is_scale) {       
	  state.sim_time_analog = vdata->vecsa[i]->creal;
	  if (i < (int)sig_map.units.size() &&
	      sig_map.units[i] != VecUnit::TIME)
	    sig_map.units[i] = VecUnit::TIME;  // refine unit now that is_scale known
	  break;
        }
      }
    }

    //DBG("www  state.sim_time_analog=%.16g  ",state.sim_time_analog );


    static long call_count = 0;
    bool verbose = (call_count == 0) || (call_count % 200 == 0);
    if (verbose)
        INFO("ng_send_data #%ld  t=%.6g %s  veccount=%d  target=%.6g %s",
            call_count,
            state.sim_time_analog * state.disp_scale, state.disp_unit, n,
            state.t_icarus_target * state.disp_scale, state.disp_unit);

    DBG("www SAVING analog data to state.analog_voltages (%d signals)", n);

    for (int i = 0; i < n; i++) {
        if (!vdata->vecsa[i]) continue;
        state.analog_voltages[i] = vdata->vecsa[i]->creal;
        if (verbose) {
            const char *nm = (i < (int)sig_map.names.size())
                             ? sig_map.names[i].c_str() : "?";
            VecUnit vu = (i < (int)sig_map.units.size()) ? sig_map.units[i] : VecUnit::VOLTAGE;
            DBG("  [%2d] %-28s = %+.6f %s", i, nm, state.analog_voltages[i], unit_str(vu));
        }
    }
    // ── Measure SPICE output step for adaptive lookahead ────────────────────
    {
        static double s_prev_t = -1.0;
        if (s_prev_t >= 0.0 && state.spice_min_dt <= 0.0) {
            double sdt = state.sim_time_analog - s_prev_t;
            if (sdt > 0.0) state.spice_min_dt = sdt;
        }
        s_prev_t = state.sim_time_analog;
    }

    // ── Evaluate analog event sentinels ───────────────────────────────────
    // Runs under state.lock on the NGSpice thread.
    // On first transient call (t=0): initialises state, does NOT fire events.
    if (!cfg.analog_events.empty() && sig_map.ready && !state.analog_event_pending) {
        char _msg[256]; _msg[0] = '\0';
        for (auto &ae : cfg.analog_events) {
            if (ae.fired_this_window) continue;
            if (ae.spice_idx_a < 0) continue;

            double va = state.analog_voltages[ae.spice_idx_a];
            double vb = (ae.node_is_diff && ae.spice_idx_b >= 0)
                        ? state.analog_voltages[ae.spice_idx_b] : 0.0;
            double v  = ae.node_is_diff ? (va - vb)
                      : ae.node_is_abs  ? std::fabs(va)
                                        : va;
            bool fires = false;

            switch (ae.type) {

            case AnalogEventEntry::Type::THRESHOLD: {
                if (std::isnan(ae.prev_value)) { ae.prev_value = v; break; }
                bool cross = false;
                if (ae.edge==AnalogEventEntry::Edge::RISING ||ae.edge==AnalogEventEntry::Edge::BOTH)
                    cross |= (ae.prev_value < ae.threshold) && (v >= ae.threshold);
                if (ae.edge==AnalogEventEntry::Edge::FALLING||ae.edge==AnalogEventEntry::Edge::BOTH)
                    cross |= (ae.prev_value > ae.threshold) && (v <= ae.threshold);
                if (cross && ae.armed) {
                    fires = true; ae.armed = false;
                    snprintf(_msg,sizeof(_msg),"threshold[%d] '%s' crossed %.4gV",
                             ae.id, ae.node_expr.c_str(), ae.threshold);
                }
                if (!ae.armed) {
                    bool rec = (ae.edge==AnalogEventEntry::Edge::RISING  && v < ae.threshold - ae.hysteresis)
                            || (ae.edge==AnalogEventEntry::Edge::FALLING && v > ae.threshold + ae.hysteresis)
                            || (ae.edge==AnalogEventEntry::Edge::BOTH &&
                               (v < ae.threshold - ae.hysteresis || v > ae.threshold + ae.hysteresis));
                    if (rec) ae.armed = true;
                }
                ae.prev_value = v;
                break;
            }

            case AnalogEventEntry::Type::WINDOW: {
                if (ae.win_first) { ae.in_window=(v>=ae.win_lo&&v<=ae.win_hi); ae.win_first=false; break; }
                bool now_in = (v >= ae.win_lo && v <= ae.win_hi);
                if (ae.in_window != now_in) {
                    fires = true;
                    snprintf(_msg,sizeof(_msg),"window[%d] '%s' %s [%.4g,%.4g]",
                             ae.id, ae.node_expr.c_str(), now_in?"re-entered":"exited",
                             ae.win_lo, ae.win_hi);
                }
                ae.in_window = now_in;
                break;
            }

            case AnalogEventEntry::Type::DURATION: {
                bool cond = ae.dur_above ? (v > ae.dur_level) : (v < ae.dur_level);
                if (ae.dur_prev_t >= 0.0) {
                    double dt = state.sim_time_analog - ae.dur_prev_t;
                    if (dt > 0.0) {
                        if (cond) {
                            ae.dur_accum_time   += dt;
                            ae.dur_accum_energy += (v + ae.dur_prev_v) * 0.5 * dt;
                        } else if (ae.dur_reset_on_exit) {
                            ae.dur_accum_time = ae.dur_accum_energy = 0.0;
                        }
                    }
                }
                ae.dur_prev_t = state.sim_time_analog;
                ae.dur_prev_v = v;
                fires = (ae.dur_hold   > 0.0 && ae.dur_accum_time   >= ae.dur_hold)
                     || (ae.dur_energy > 0.0 && ae.dur_accum_energy >= ae.dur_energy);
                if (fires)
                    snprintf(_msg,sizeof(_msg),
                        "duration[%d] '%s' %s %.4gV: t=%.4gs(>=%.4gs) E=%.4gVs(>=%.4gVs)",
                        ae.id, ae.node_expr.c_str(),
                        ae.dur_above?"above":"below", ae.dur_level,
                        ae.dur_accum_time, ae.dur_hold,
                        ae.dur_accum_energy, ae.dur_energy);
                break;
            }

            case AnalogEventEntry::Type::PEAK: {
                if (ae.peak_first) { ae.peak_prev_v=v; ae.peak_first=false; break; }
                double dvdt = v - ae.peak_prev_v;
                bool sign_chg = (ae.peak_prev_dvdt>0.0 && dvdt<0.0)
                             || (ae.peak_prev_dvdt<0.0 && dvdt>0.0);
                if (sign_chg) {
                    bool is_max = (ae.peak_prev_dvdt > 0.0);
                    if (ae.peak_mode==AnalogEventEntry::PeakMode::ANY
                     ||(ae.peak_mode==AnalogEventEntry::PeakMode::MAX &&  is_max)
                     ||(ae.peak_mode==AnalogEventEntry::PeakMode::MIN && !is_max)) {
                        fires = true;
                        snprintf(_msg,sizeof(_msg),"peak[%d] '%s' %s at v=%.4g",
                                 ae.id,ae.node_expr.c_str(),is_max?"MAX":"MIN",ae.peak_prev_v);
                    }
                }
                ae.peak_prev_dvdt = dvdt;
                ae.peak_prev_v    = v;
                break;
            }
            } // switch

            if (!fires) continue;
            ae.fired_this_window       = true;
            state.analog_event_pending = 1;
            state.analog_event_time    = state.sim_time_analog;
            state.analog_event_id      = ae.id;
            strncpy(state.analog_event_msg, _msg, 255);
            state.analog_event_msg[255] = '\0';
            // Trip gate early so SPICE stops here
            if (state.sim_time_analog < state.t_icarus_target)
                state.t_icarus_target = state.sim_time_analog;
            INFO("[sentinel] FIRED t=%.6g ns: %s", state.sim_time_analog*1e9, _msg);
            break;
        }
    }

    call_count++;

    //DBG("www  time=%.10g target=%.6g",state.sim_time_analog , state.t_icarus_target);

    pthread_mutex_unlock(&state.lock);



    // ── Time gate: hold SPICE until it reaches Icarus sim time ─────────────
    // t_icarus_target semantics:
    //   0        — bootstrap sentinel: let the very first handshake through
    //              unconditionally so Icarus gets its initial voltage snapshot.
    //   DBL_MAX  — disarmed: SPICE blocks here until calltf arms the gate for
    //              the next LATCH (writes a real time value).
    //   T > 0    — armed: SPICE blocks until sim_time_analog >= T.
    //
    // CRITICAL ORDERING: the gate is DISARMED (set to DBL_MAX) BEFORE posting
    // analog_done.  This prevents the race where SPICE fires a second ng_send_data
    // call between the POST and calltf updating the target for the next LATCH —
    // that second call would see the stale previous target and handshake spuriously.
    // By setting DBL_MAX first, any ng_send_data call after the handshake blocks
    // until calltf writes the next real Icarus time.
    {
        double target = state.t_icarus_target;  // snapshot once
        bool is_bootstrap = (target == 0.0);

        if (!is_bootstrap) {
            if (target >= DBL_MAX / 2) {
                DBG("ng_send_data: GATE HOLD (disarmed)  spice=%.6g %s",
                    state.sim_time_analog * state.disp_scale, state.disp_unit);
                return 0;   // disarmed — wait for calltf to arm with next target
            }
            if (state.sim_time_analog < target) {
                DBG("ng_send_data: GATE HOLD  spice=%.6g %s < target=%.6g %s",
                    state.sim_time_analog * state.disp_scale, state.disp_unit,
                    target * state.disp_scale, state.disp_unit);
                return 0;   // SPICE has not yet reached Icarus time — keep running
            }
	    //DBG("www  time=%+.10g >= target=%.6g",state.sim_time_analog , state.t_icarus_target);
        }
        // Gate passed (or bootstrap). Log before disarming.
        if (!is_bootstrap) {
            DBG("ng_send_data: GATE passed  spice=%.4g %s  icarus_target=%.4g %s",
                state.sim_time_analog * state.disp_scale, state.disp_unit,
                target * state.disp_scale, state.disp_unit);
        } else {
            DBG("ng_send_data: GATE bootstrap pass  spice=%.4g %s",
                state.sim_time_analog * state.disp_scale, state.disp_unit);
        }
        // DISARM before POST — calltf will re-arm with the next LATCH's target
        // after it consumes the analog_done token.  Any ng_send_data call between
        // POST and calltf's re-arm sees DBL_MAX and blocks safely.
        state.last_armed_target = is_bootstrap ? 0.0 : target;
        state.t_icarus_target = DBL_MAX;

        // ── Diagnostic: gate just tripped ──────────────────────────────
        if (!is_bootstrap) {
            double overshoot = state.sim_time_analog - target;
            INFO("[gate] TRIPPED  spice=%.6g ns  target=%.6g ns"
                 "  overshoot=%.4g ns%s",
                 state.sim_time_analog * 1e9, target * 1e9,
                 overshoot * 1e9,
                 (state.analog_event_pending ? "  [SENTINEL FIRED]" : ""));
        }
    }



    // ── Handshake with Icarus ─────────────────────────────────────────────
    pthread_mutex_lock(&state.lock);
    state.analog_generation++;
    int cur_gen = state.analog_generation;
    double spice_at_handshake = state.sim_time_analog;
    pthread_mutex_unlock(&state.lock);

    DBG("ng_send_data: POST analog_done  t=%.4g %s  gen=%d",
        state.sim_time_analog * state.disp_scale, state.disp_unit, cur_gen);
    pipesem_post(&state.sem_analog_done);

    DBG("ng_send_data: WAIT digital_done ...");
    if (!state.shutting_down)
        pipesem_wait(&state.sem_digital_done);
    if (state.shutting_down) {
        DBG("ng_send_data: shutting down — returning 1 to abort transient");
        // Returning non-zero sets do_halt=TRUE inside NGSpice, which aborts
        // the running .tran and causes ngSpice_Command("run") to return.
        // This is the correct shared-library abort mechanism.
        // ngSpice_Command("halt") is NOT a valid command in synchronous mode.
        return 1;
    }
    DBG("ng_send_data: GOT  digital_done");

    // ── SPICE CAUGHT UP printout ─────────────────────────────────────────
    // last_armed_target: the Icarus time that gated this handshake (0 = bootstrap).
    // catchup_error:     how far SPICE overshot; bounded by one .tran output step.
    if (state.last_armed_target > 0.0) {
        double catchup_error = spice_at_handshake - state.last_armed_target;
        fprintf(stderr,
            "[bridge] SPICE CAUGHT UP"
            "  spice_delivered=%.6g %s"
            "  icarus_target=%.6g %s"
            "  catchup_error=%.6g %s\n",
            spice_at_handshake * state.disp_scale, state.disp_unit,
            state.last_armed_target * state.disp_scale, state.disp_unit,
            catchup_error * state.disp_scale, state.disp_unit);
        fflush(stderr);
    }
    DBG("ng_send_data: handshake complete  spice=%.4g %s  icarus_target=%.4g %s",
        state.sim_time_analog * state.disp_scale, state.disp_unit,
        state.last_armed_target * state.disp_scale, state.disp_unit);

    // ── DAC alters ────────────────────────────────────────────────────────
    // Alters are now applied by flush_dac_alters() on the ICARUS THREAD,
    // called inside get_analog_voltage_calltf BEFORE pipesem_post(digital_done).
    // This guarantees NGSpice sees the new DAC values before resuming —
    // fixing the one-cycle-late bug where alters ran here (AFTER digital_done
    // was consumed) and sar_bits changes (fired after $get returns) were
    // always one full latch period late reaching SPICE.
    //
    // Nothing to do here anymore.  dac_dirty is cleared by flush_dac_alters.
    DBG("ng_send_data: handshake complete (alters handled by flush_dac_alters on Icarus thread)");

    return 0;
}

// Called when NGSpice simulation status changes (required by ngSpice_Init)
// SendStat signature: int(char* status_str, int id, void* userdata)
// NGSpice calls this periodically during simulation to report progress.
// CRITICAL: returning non-zero from SendStat tells NGSpice to ABORT the
// current analysis. This is the correct way to stop a foreground "run"
// from outside (bg_halt only works for bg_run, not foreground run).
int ng_send_stat(char *status, int id, void *userdata) {
    (void)id; (void)userdata;
    DBG(">> \n");
    if (status && *status)
        DBG("[NGSpice status] %s", status);
    if (state.shutting_down) {
        fprintf(stderr, "[bridge] ng_send_stat: returning 1 to abort NGSpice transient\n");
        fflush(stderr);
        return 1;   // non-zero → NGSpice aborts analysis immediately
    }
    return 0;
}


// ── Fatal error: print diagnostic, stop both simulators cleanly ──────────
// NGSpice will be asked to quit (writes .raw), Icarus gets $finish (writes
// VCD footer). Both output files are preserved even on error.
static void bridge_fatal(const char *fmt, ...) {
    va_list ap;
    fprintf(stderr, "\n[bridge] FATAL: ");
    va_start(ap, fmt); vfprintf(stderr, fmt, ap); va_end(ap);
    fprintf(stderr, "\n[bridge] Stopping simulation. Output files will be written.\n\n");
    state.shutting_down = 1;
    pipesem_post(&state.sem_digital_done);  // unblock ng_send_data if waiting
    pipesem_post(&state.sem_analog_done);   // unblock $get_analog_voltage if waiting
    vpi_control(vpiFinish, 1);              // stop Icarus → triggers end_of_sim_cb
    // end_of_sim_cb will join ngspice_thread (which calls write+quit after run returns)
}

// Called when NGSpice wants to exit.  Always return 1 (allow teardown).
// With the co_sim guard in the netlist, this is only called by the bridge's
// own ngSpice_Command("quit") during co-sim — never by .control's "quit".
// Wake Icarus here as the earliest notification that NGSpice is done
// (Icarus may still be blocked on sem_analog_done if SPICE ended before $finish).
int ng_exit(int exitstatus, bool immediate, bool quitexit, int id, void *userdata) {
    (void)exitstatus; (void)immediate; (void)quitexit; (void)id; (void)userdata;
    state.ngspice_did_quit = 1;
    DBG("ng_exit: NGSpice quitting -- waking Icarus");

    DBG("www %d\n",state.shutting_down);
    //TODO: debug pipesem_wait/post debug sequence
    //      sometimes (likely when ngspice finishes before icarus)
    //      icarus hangs on wait so that we have to
    //      post sem here even if state.shutting_down==true

    if (!state.shutting_down) {
        state.shutting_down = 1;
        pipesem_post(&state.sem_analog_done);
        pipesem_post(&state.sem_digital_done);
    }
    return 1;
}



// Called once after "run" with vector metadata.
// Builds the name→index map.  The bridge is generic — it does not require
// any particular signal names.  Verilog uses $analog_sig_index("name") to
// look up indices at runtime; $get_analog_voltage(-1) returns 0.0 with a
// clear error message if a name is not found.
int ng_send_init_data(pvecinfoall intdata, int id, void *userdata) {
    (void)id; (void)userdata;
    DBG(">> \n");

    print_logo();

    if (!intdata) return 0;

    fprintf(stderr, "[NGSpice] plot: %s  vectors: %d\n",
            intdata->type ? intdata->type : "?", intdata->veccount);

    sig_map.build(intdata);

    fprintf(stderr, "[bridge sigmap] ready — %d vectors available via $analog_sig_index()\n",
            (int)sig_map.names.size());

    // Resolve spice_idx for every expose_analog entry now that sig_map is ready.
    for (auto &ee : cfg.expose_entries) {
        ee.spice_idx = sig_map.index_of(ee.spice_name);
        if (ee.spice_idx < 0)
            fprintf(stderr, "[bridge expose] WARNING: spice signal '%s' not found in "
                    "sig_map — %s will remain 0.0\n",
                    ee.spice_name.c_str(), ee.verilog_name.c_str());
        else {
            VecUnit vu = (ee.spice_idx < (int)sig_map.units.size())
                         ? sig_map.units[ee.spice_idx] : VecUnit::VOLTAGE;
            const char *sat_desc = !ee.sat_enabled ? "raw" :
                                    ee.sat_soft     ? "soft-sat" : "hard-clamp";
            fprintf(stderr, "[bridge expose] spice '%s'[%d] (%s) -> %s  [%s]\n",
                    ee.spice_name.c_str(), ee.spice_idx,
                    unit_str(vu), ee.verilog_name.c_str(), sat_desc);
            if (vu == VecUnit::CURRENT)
                fprintf(stderr, "[bridge expose] NOTE: '%s' is a branch current (A) "
                        "— Verilog real holds Amperes, not Volts\n",
                        ee.spice_name.c_str());
            if (vu == VecUnit::TIME)
                fprintf(stderr, "[bridge expose] NOTE: '%s' is the time scale vector (s)\n",
                        ee.spice_name.c_str());
        }
    }

    // ── Resolve spice_idx_a/b for analog event sentinels ──────────────────
    for (auto &ae : cfg.analog_events) {
        ae.spice_idx_a = sig_map.index_of(ae.node_a);
        if (ae.spice_idx_a < 0)
            fprintf(stderr, "[bridge sentinel] WARNING: event[%d] node '%s' not in sig_map\n",
                    ae.id, ae.node_a.c_str());
        else
            fprintf(stderr, "[bridge sentinel] event[%d] '%s' -> sig_map[%d]\n",
                    ae.id, ae.node_a.c_str(), ae.spice_idx_a);
        if (ae.node_is_diff && !ae.node_b.empty()) {
            ae.spice_idx_b = sig_map.index_of(ae.node_b);
            if (ae.spice_idx_b < 0)
                fprintf(stderr, "[bridge sentinel] WARNING: event[%d] node_b '%s' not in sig_map\n",
                        ae.id, ae.node_b.c_str());
        }
    }

    // Cross-check cfg digital sources range
    if (!cfg.digital_sources.empty()) {
        int max_idx = cfg.digital_sources.rbegin()->first;
        fprintf(stderr, "[bridge cfg+sigmap] %d digital output(s) configured (max index %d)\n",
                (int)cfg.digital_sources.size(), max_idx);
    }

    // remember it here because when ngspice 4.5  calculates initial values
    // for nodes we can't find out what vector is time using 
    //"classical" method in ng_send_data()
    time_vector_idx = sig_map.index_of("time");
    sig_map.units[time_vector_idx] = VecUnit::TIME;
    if (time_vector_idx < 0) {
        time_vector_idx = 0;  // fallback to first vector
	DBG("ERROR: failed to get time vector number from ngspice,  no time vector found — using vecsa[0] as time");
	fprintf(stderr, "ERROR: failed to get time vector number from ngspice,"
		" may fail to track ngspice simulation time!");

        //DBG("www  note: no time vector found — using vecsa[0] as time\n");
    } else {
      //DBG("www time vector found at index %d\n", time_vector_idx);

	DBG("time vector at initialisation id %d\n",time_vector_idx);
    }

    return 0;
}

// ── VPI end-of-simulation: clean shutdown ────────────────────────────────
static PLI_INT32 end_of_sim_cb(p_cb_data cb) {
    (void)cb;
    fprintf(stderr, "[bridge] end of simulation — signalling NGSpice to abort\n");
    fflush(stderr);

    // 1. Mark shutting_down so ng_send_data returns 1 on its next call.
    //    Returning non-zero from ng_send_data sets do_halt=TRUE inside NGSpice,
    //    which aborts the .tran and causes ngSpice_Command("run") to return.
    //    This is the correct shared-library abort mechanism — there is no
    //    "halt" command in synchronous (non-bg) ngspice shared-lib mode.
    state.shutting_down = 1;

    // 2. Unblock ng_send_data if it is blocked on digital_done,
    //    so it can reach the shutting_down check and return 1.
    pipesem_post(&state.sem_digital_done);
    pipesem_post(&state.sem_analog_done);   // unblock $get_analog_voltage too

    // 3. Join the NGSpice thread. ngspice_thread_func calls
    //    ngSpice_Command("write") + ("quit") after "run" returns, then exits.
    //    pthread_join does not touch VPI state — safe from a VPI callback.
    //    This blocks vvp postsim teardown until the .raw file is written.
    if (ngspice_thread) {
        pthread_join(ngspice_thread, NULL);
        fprintf(stderr, "[bridge] NGSpice thread joined — .raw file written\n");
        fflush(stderr);
    }
    return 0;
}

// ═════════════════════════════════════════════════════════════
// ANALOG REAL UPDATE  (Icarus thread only)
//
// Called from $get_analog_voltage_calltf after pipesem_wait(analog_done)
//   • analog_voltages[] holds the fresh SPICE snapshot
//   • we are on the Icarus thread — vpi_put_value is safe
//   • SPICE is still paused on digital_done — no race on analog_voltages[]
//
// Expose mode (set by verilog_name containing a dot):
//   Hierarchical inject:  vpi_handle_by_name("tb_mixed.dut.Vout_plus", NULL)
//   No generated .v file needed — single iverilog compile command always works.
// ═════════════════════════════════════════════════════════════
static void update_exposed_reals(void) {
    DBG(">>\n");
    for (auto &ee : cfg.expose_entries) {
        // Lazy handle resolution on Icarus thread — safe to call vpi_handle_by_name here.
        if (!ee.handle) {
            // verilog_name is always a full hierarchical path (e.g. "tb_mixed.dut.Vout_plus").
            // Shim module removed: no bridge_analog_signals.v generated or needed.
            std::string full = ee.verilog_name;
            ee.handle = vpi_handle_by_name(const_cast<char *>(full.c_str()), NULL);
            if (ee.handle)
                fprintf(stderr, "[bridge expose] lazy-resolved %s\n", full.c_str());
            else {
                static std::set<std::string> *warned = nullptr;
                if (!warned) warned = new std::set<std::string>();
                if (warned->insert(full).second) {
		    DBG("www\n");
                    fprintf(stderr, "[bridge expose] WARNING: %s not found — "
                            "does that real var exist in the design?\n", full.c_str());
                }
                continue;
            }
        }
        if (ee.spice_idx < 0) {
            // sig_map built but signal not found — warn once, then skip.
            if (sig_map.ready) {
	      //TODO: use "missing" later to print out it's full contents? 
                static std::set<std::string> *missing = nullptr;
                if (!missing) missing = new std::set<std::string>();
                if (missing->insert(ee.spice_name).second)
                    fprintf(stderr, "[bridge expose] WARNING: spice signal '%s' not in "
                            "sig_map — '%s' will stay 0. Check ota_analog.sp node names.\n",
                            ee.spice_name.c_str(), ee.verilog_name.c_str());
            }
            continue;
        }

	if (ee.spice_idx >= NETLIST_ANALOG_VOLTAGES_MAX) {
	  fprintf(stderr, "[bridge] ERROR: requested netlist signal num is out of range (%d >=  NETLIST_ANALOG_VOLTAGES_MAX==%d)\n",
		  ee.spice_idx,NETLIST_ANALOG_VOLTAGES_MAX);
	  continue;
	}

	////DBG("www  time=%+.10g time_vector_idx=%d  target=%.6g state.analog_voltages[ee.spice_idx]=%.6g"
	////    " state.analog_voltages[time_vector_idx]=%.6g",
	////state.sim_time_analog,time_vector_idx  , state.t_icarus_target,state.analog_voltages[ee.spice_idx],
	////state.analog_voltages[time_vector_idx] );


        double val = apply_saturation(state.analog_voltages[ee.spice_idx], ee, ee.spice_idx);
        s_vpi_value rv;
        rv.format     = vpiRealVal;
        rv.value.real = val;
        vpi_put_value(ee.handle, &rv, NULL, vpiNoDelay);
        DBG("expose: %s = %+.16f  (spice[%d]='%s')",
            ee.verilog_name.c_str(), val,
            ee.spice_idx, ee.spice_name.c_str());
    }
}

// ═════════════════════════════════════════════════════════════
// flush_dac_alters()  —  Icarus thread only
//
// WHY THIS MUST RUN ON THE ICARUS THREAD, NOT IN ng_send_data:
//
//   Old flow (broken):
//     Icarus: $get_analog_voltage → wait(analog_done) → post(digital_done)
//     NGSpice: post(analog_done) → wait(digital_done) → run alters → resume
//     Icarus: reads voltages → decides bit → writes sar_bits
//     cbValueChange: fires AFTER sar_bits written → dac_dirty=1
//     *** But digital_done was already consumed — alters run one cycle late ***
//
//   The result: every alter is delivered to NGSpice one full SAR latch period
//   after the bit decision.  The DAC voltage seen by SPICE during the NEXT
//   latch always reflects the bit decided at the PREVIOUS latch — completely
//   wrong.  Vbit_p7 never departs 0.9 V because the bootstrap sar_bits write
//   happens after the first digital_done is consumed.
//
//   Fixed flow:
//     Icarus: $get_analog_voltage → wait(analog_done)
//     NGSpice: post(analog_done) → wait(digital_done)   ← paused here
//     Icarus: update_exposed_reals()
//             flush_dac_alters()   ← alters run NOW, NGSpice still paused
//             post(digital_done)   ← NGSpice resumes with new DAC values
//     Icarus: reads voltages → decides bit → writes sar_bits
//     cbValueChange: fires → dac_dirty=1
//     (Next cycle) flush_dac_alters picks up dac_dirty before next resume
//
//   ngSpice_Command("alter ...") is safe to call from the Icarus thread while
//   NGSpice is blocked on pipesem_wait(digital_done): the NGSpice thread is
//   not executing any simulation code, so there is no concurrent state access.
//   NGSpice's command interpreter processes the alter immediately (synchronous).
//
// Called: inside get_analog_voltage_calltf after analog_done wait,
//         before pipesem_post(digital_done).
// ═════════════════════════════════════════════════════════════
static void flush_dac_alters(void) {
    DBG(">> \n");
    pthread_mutex_lock(&state.lock);
    if (!state.dac_dirty) {
        pthread_mutex_unlock(&state.lock);
        INFO("flush_dac_alters: dac_dirty=0 — no alter needed"
             " (watch callbacks not fired, or sar_bits unchanged)");
        return;
    }
    state.dac_dirty = 0;   // clear first so a concurrent cbValueChange re-arms cleanly

    // Snapshot the values we need before releasing the lock
    // (ngSpice_Command must NOT be called under the mutex — it may block)
    struct AlterCmd { char cmd[128]; };
    std::vector<AlterCmd> cmds;

    //TODO: verify that "alter command" fits into AlterCmd array size
    for (auto &kv : cfg.digital_sources) {
        int didx = kv.first;
        if (didx < 0 || didx >= 16) continue;
        AlterCmd ac;
        double vout = state.digital_outputs[didx] ? cfg.vref : 0.0;
        snprintf(ac.cmd, sizeof(ac.cmd), "alter %s dc=%g", kv.second.c_str(), vout);
        cmds.push_back(ac);
    }
    for (auto &we : cfg.watch_entries) {
        if (!we.handle) continue;
        int slot = we.slot;
        if (slot < 0 || slot >= 64) continue;
        AlterCmd ac;
        double vout;
        if (we.is_real) {
            // Real-type watch: voltage was captured verbatim from the Verilog real.
            // No 0/v_high binary mapping — use the stored double directly.
            vout = state.real_watch_voltages[slot];
	    DBG("www  real vout=%+.10g ", vout);
        } else {
            vout = state.digital_outputs[slot] ? we.v_high : 0.0;
	    DBG("www  logic vout=%+.10g ", vout);
        }
        snprintf(ac.cmd, sizeof(ac.cmd), "alter %s dc=%g", we.spice_source.c_str(), vout);
        cmds.push_back(ac);
    }
    pthread_mutex_unlock(&state.lock);

    for (auto &ac : cmds) {
        INFO("flush_dac_alters: ngSpice_Command(\"%s\")", ac.cmd);
        ngSpice_Command(ac.cmd);
    }
    INFO("flush_dac_alters: %zu alter(s) applied  dac_dirty cleared", cmds.size());
}

// ─────────────────────────────────────────────────────────
// on_analog_event_inject — cbAfterDelay callback (Icarus thread, at T_event)
//
// By the time this fires, Icarus VPI time == T_event.
// analog_voltages[] already holds the T_event snapshot.
// update_exposed_reals() was already called in ensure_spice_sync.
// We write event metadata into Verilog variables so the testbench reacts.
// ─────────────────────────────────────────────────────────
struct AEPayload { int ev_id; double t_event; char msg[256]; };

static PLI_INT32 on_analog_event_inject(p_cb_data cbd) {
    AEPayload *d = (AEPayload*)cbd->user_data;
    if (!d) return 0;

    // Read actual VPI time to verify cbAfterDelay fired at the right moment.
    s_vpi_time vt_cb; vt_cb.type = vpiSimTime;
    vpi_get_time(NULL, &vt_cb);
    double t_cb = (double)(((uint64_t)vt_cb.high << 32) | (uint64_t)vt_cb.low)
                  * state.tick_to_sec;

    INFO("[analog_event] INJECT  vpi_time=%.6g ns  sentinel_t=%.6g ns"
         "  skew=%.4g ps  event[%d]: %s",
         t_cb * 1e9, d->t_event * 1e9,
         (t_cb - d->t_event) * 1e12,
         d->ev_id, d->msg);
    if (d->ev_id >= 0 && d->ev_id < (int)cfg.analog_events.size()) {
        auto &ae = cfg.analog_events[d->ev_id];
        if (ae.verilog_time_h) {
            s_vpi_value rv; rv.format = vpiRealVal; rv.value.real = d->t_event;
            vpi_put_value(ae.verilog_time_h, &rv, NULL, vpiNoDelay);
        }
        if (ae.verilog_id_h) {
            s_vpi_value rv; rv.format = vpiIntVal; rv.value.integer = (PLI_INT32)d->ev_id;
            vpi_put_value(ae.verilog_id_h, &rv, NULL, vpiNoDelay);
        }
    }
    delete d;
    return 0;
}

// ═════════════════════════════════════════════════════════════
// ensure_spice_sync()  —  Icarus thread only
//
// Core of the bridge handshake.  Any calltf that needs a fresh SPICE snapshot
// (or just needs SPICE to be live and sig_map ready) calls this first.
//
// Behaviour:
//   • If called at a NEW Icarus timestep (t_now > last_handshake_icarus_time):
//       Arms the gate, blocks on analog_done, calls update_exposed_reals(),
//       flushes DAC alters, posts digital_done, marks timestep served.
//       This is the ONLY place the handshake semaphores are touched.
//   • If called at the SAME timestep as a previous sync:
//       Returns immediately — snapshot already fresh, no semaphore activity.
//   • On shutdown: calls vpi_control(vpiFinish) and returns false.
//
// Returns true  → snapshot is fresh, safe to read analog_voltages[].
//         false → simulation is ending, caller should return immediately.
//
// Bootstrap: because last_handshake_icarus_time starts at 0 and Icarus
// simulation time starts at 0+ε on the first posedge, the very first call
// to ensure_spice_sync() from ANY system task is the bootstrap — no special
// $get_analog_voltage(0) call required in the testbench.
// ═════════════════════════════════════════════════════════════
static bool ensure_spice_sync(void) {
    DBG(">> \n");
    s_vpi_time vt; vt.type = vpiSimTime;
    vpi_get_time(NULL, &vt);
    double t_now = (double)(((uint64_t)vt.high << 32) | (uint64_t)vt.low)
                   * state.tick_to_sec;

    if (t_now <= state.last_handshake_icarus_time)
        return true;   // same timestep — already synced

    // ══════════════════════════════════════════════════════════════════════
    // TWO-PHASE HANDSHAKE
    //
    // PHASE A — sync to T_now (classical):
    //   SPICE runs to exactly t_now.  analog_voltages[] = SPICE(t_now).
    //   update_exposed_reals() and flush_dac_alters() run here.
    //   Exposed signals are time-aligned to Icarus.  DAC alters applied.
    //
    // PHASE B — sentinel lookahead (only when analog_events configured):
    //   SPICE continues from t_now to t_now+delta.
    //   Sentinels evaluate as SPICE steps through the window.
    //   If a sentinel fires, cbAfterDelay is registered before SPICE resumes.
    //   SPICE is released to run to the next Icarus event.
    //
    // WITHOUT sentinels: only Phase A runs.  Identical to original design.
    // ══════════════════════════════════════════════════════════════════════

    // ── PHASE A: classical sync to t_now ──────────────────────────────────
    state.t_icarus_target  = t_now;
    state.gate_master_time = t_now;

    DBG("ensure_spice_sync: PHASE A  blocking at icarus=%.6g ns", t_now*1e9);
    pipesem_wait(&state.sem_analog_done);

    if (state.shutting_down) {
        fprintf(stderr, "[bridge] spice_sync: NGSpice ended — terminating\n");
        fflush(stderr);
        vpi_control(vpiFinish, 0);
        return false;
    }

    // analog_voltages[] now holds SPICE(t_now) — exactly right for expose.
    double t_prev_handshake = state.last_handshake_icarus_time;  // save before update
    state.last_handshake_icarus_time = t_now;
    update_exposed_reals();
    flush_dac_alters();

    // ── PHASE B: sentinel lookahead ───────────────────────────────────────
    if (!cfg.analog_events.empty()) {

        // Compute lookahead delta (same formula as before).
        // delta = previous inter-event interval; exact for regular clocks.
#ifdef vpiNextSimTime
        // Future Icarus: read next event time directly from event heap.
        s_vpi_time vt_next;
        vt_next.type = vpiNextSimTime;
        vt_next.high = 0; vt_next.low = 0; vt_next.real = 0.0;
        vpi_get_time(NULL, &vt_next);
        double t_next = (double)(((uint64_t)vt_next.high << 32)
                                 | (uint64_t)vt_next.low)
                        * state.tick_to_sec;
        double lookahead = (t_next > t_now && t_next <= t_now + 10e-6)
                           ? (t_next - t_now)
                           : (state.spice_min_dt > 0.0 ? state.spice_min_dt*10.0 : 1e-9);
#else
        // Icarus 13: adaptive delta heuristic — exact for regular clocks.
        // NOTE: vpiNextSimTime does not exist as a vpi_get_time() type in
        // Icarus 13 (only types 1/2/3 are valid; cbNextSimTime=8 is a callback
        // reason, not a time type — passing it aborts with assert(0)).
        double lookahead = t_now - t_prev_handshake;  // uses saved value from before Phase A
        double min_d = (state.spice_min_dt > 0.0) ? state.spice_min_dt * 10.0 : 1e-9;
        if (lookahead < min_d) lookahead = min_d;
        if (lookahead > 10e-6) lookahead = 10e-6;
#endif

        double t_sentinel_end = t_now + lookahead;
        for (auto &ae : cfg.analog_events) ae.fired_this_window = false;

        INFO("[sentinel] WINDOW OPEN  icarus_now=%.6g ns  target=%.6g ns"
             "  lookahead=%.4g ns  sentinels=%zu",
             t_now*1e9, t_sentinel_end*1e9, lookahead*1e9, cfg.analog_events.size());

        // Arm gate for Phase B window, release SPICE to run.
        state.t_icarus_target  = t_sentinel_end;
        state.gate_master_time = t_now;
        pipesem_post(&state.sem_digital_done);   // SPICE runs t_now → t_sentinel_end

        // Block until SPICE reaches t_sentinel_end (or fires a sentinel early).
        pipesem_wait(&state.sem_analog_done);

        if (state.shutting_down) {
            fprintf(stderr, "[bridge] spice_sync: NGSpice ended during Phase B\n");
            fflush(stderr);
            vpi_control(vpiFinish, 0);
            return false;
        }

        INFO("[sentinel] WINDOW CLOSED  woke_at_icarus=%.6g ns  spice_stopped=%.6g ns"
             "  pending=%d",
             t_now*1e9, state.sim_time_analog*1e9, state.analog_event_pending);

        // Inject cbAfterDelay if a sentinel fired inside the window.
        if (state.analog_event_pending) {
            double t_event = state.analog_event_time;
            int    ev_id   = state.analog_event_id;
            state.analog_event_pending = 0;

            AEPayload *payload = new AEPayload;
            payload->ev_id   = ev_id;
            payload->t_event = t_event;
            strncpy(payload->msg, state.analog_event_msg, 255);
            payload->msg[255] = '\0';

            double   dsec   = (t_event > t_now) ? (t_event - t_now) : 0.0;
            uint64_t dticks = (dsec > 0.0)
                              ? (uint64_t)(dsec / state.tick_to_sec + 0.5)
                              : 1ULL;

            s_vpi_time delay_t;
            delay_t.type = vpiSimTime;
            delay_t.high = (PLI_UINT32)(dticks >> 32);
            delay_t.low  = (PLI_UINT32)(dticks & 0xFFFFFFFFULL);
            delay_t.real = 0.0;

            s_cb_data ae_cb; memset(&ae_cb, 0, sizeof(ae_cb));
            ae_cb.reason    = cbAfterDelay;
            ae_cb.cb_rtn    = on_analog_event_inject;
            ae_cb.time      = &delay_t;
            ae_cb.user_data = (PLI_BYTE8*)payload;

            vpiHandle h = vpi_register_cb(&ae_cb);
            if (!h) {
                fprintf(stderr, "[bridge] WARNING: cbAfterDelay failed for event[%d]\n", ev_id);
                delete payload;
            } else {
                vpi_free_object(h);
                INFO("[analog_event] cbAfterDelay +%.3g ps -> fires at %.6g ns (event[%d]: %s)",
                     dsec*1e12, t_event*1e9, ev_id, payload->msg);
            }
        }

        pipesem_post(&state.sem_digital_done);  // SPICE continues past t_sentinel_end

    } else {
        // No sentinels: release SPICE immediately (original single-phase behaviour).
        pipesem_post(&state.sem_digital_done);
    }

    DBG("ensure_spice_sync: done  spice=%.6g %s  gen=%d",
        state.sim_time_analog * state.disp_scale, state.disp_unit,
        state.analog_generation);
    return true;
}

static PLI_INT32 get_analog_voltage_sizetf(PLI_BYTE8 *ud) { (void)ud; return 64; }

// $get_analog_voltage(node_index) → real
// node_index is obtained from $analog_sig_index("outp") — do NOT hardcode.
static PLI_INT32 get_analog_voltage_calltf(PLI_BYTE8 *ud) {
    (void)ud;
    DBG(">> \n");

    vpiHandle systf    = vpi_handle(vpiSysTfCall, NULL);
    vpiHandle arg_iter = vpi_iterate(vpiArgument, systf);
    vpiHandle arg      = vpi_scan(arg_iter);

    s_vpi_value val; val.format = vpiIntVal;
    vpi_get_value(arg, &val);
    int idx = val.value.integer;
    vpi_free_object(arg_iter);

    // Out-of-range: return 0.0 without blocking — caller's $analog_sig_index
    // returned -1 (signal not in netlist) or sig_map not ready yet.
    if (idx < 0 || idx >= NETLIST_ANALOG_VOLTAGES_MAX) {
        fprintf(stderr, "[bridge] ERROR: $get_analog_voltage(%d): "
                "index out of range (sig_map has %d vectors). "
                "Did $analog_sig_index() return -1?\n",
                idx, (int)sig_map.names.size());
        s_vpi_value ret; ret.format = vpiRealVal; ret.value.real = 0.0;
        vpi_put_value(systf, &ret, NULL, vpiNoDelay);
	//DBG("www  time=%+.10g  target=%.6g",state.sim_time_analog , state.t_icarus_target);
        return 0;
    }

    const char *nm = (idx < (int)sig_map.names.size())
                     ? sig_map.names[idx].c_str() : "OUT_OF_RANGE";

    // ensure_spice_sync() handles the blocking/non-blocking decision:
    // blocks on the first call at each new Icarus timestep, returns immediately
    // on subsequent calls at the same timestep.  Also runs update_exposed_reals()
    // and flush_dac_alters() while SPICE is paused.
    if (!ensure_spice_sync()) {
        s_vpi_value ret; ret.format = vpiRealVal; ret.value.real = 0.0;
        vpi_put_value(systf, &ret, NULL, vpiNoDelay);
	//DBG("www  time=%+.10g  target=%.6g",state.sim_time_analog , state.t_icarus_target);
        return 0;
    }

    DBG("$get_analog_voltage(%d='%s'): returning %+.6f V", idx, nm,
        state.analog_voltages[idx]);

    s_vpi_value ret; ret.format = vpiRealVal;
    ret.value.real = state.analog_voltages[idx];  // raw value — caller scales in Verilog
    vpi_put_value(systf, &ret, NULL, vpiNoDelay);

    //DBG("www  time=%+.10g  target=%.6g",state.sim_time_analog , state.t_icarus_target);

    return 0;
}

// $set_digital_output(index, value) → void
// Stores a single bit value into digital_outputs[].
// Does NOT trigger any semaphore or alter command immediately.
// Call $commit_digital_outputs() after setting all bits if you want the new
// DAC values pushed to NGSpice.  Without $commit, values are stored but
// SPICE sources are not altered — harmless if this always block only reads
// analog signals and does not drive the DAC.
//TODO: implement capability to set by name, not only by number
static PLI_INT32 set_digital_output_calltf(PLI_BYTE8 *ud) {
    (void)ud;
//TODO: implement capability to set by name, not only by number
    vpiHandle systf    = vpi_handle(vpiSysTfCall, NULL);
    vpiHandle arg_iter = vpi_iterate(vpiArgument, systf);

    vpiHandle a1 = vpi_scan(arg_iter);
    s_vpi_value v1; v1.format = vpiIntVal;
    vpi_get_value(a1, &v1);
    int idx = v1.value.integer;

    vpiHandle a2 = vpi_scan(arg_iter);
    s_vpi_value v2; v2.format = vpiIntVal;
    vpi_get_value(a2, &v2);
    int dval = v2.value.integer;

    if (idx < 0 || idx >= 16) idx = 0;

    pthread_mutex_lock(&state.lock);
    state.digital_outputs[idx] = dval;
    pthread_mutex_unlock(&state.lock);

    DBG("$set_digital_output(%d, %d): stored", idx, dval);
    vpi_free_object(arg_iter);
    return 0;
}

// $commit_digital_outputs() → void
// Marks that new DAC values are pending (sets dac_dirty=1).
// The bridge reads dac_dirty in ng_send_data after the next digital_done
// and runs "alter <source> dc=<V>" for every configured digital output.
//
// No semaphore is posted here — SPICE was already unblocked by the
// auto-post inside $get_analog_voltage.  $commit is purely a flag:
// "apply my new digital_outputs[] values to SPICE at the next opportunity."
//
// Alters take effect within ~10ps of SPICE time after the snapshot.
// If same-snapshot DAC effect is needed, call $set_digital_output/$commit
// BEFORE $get_analog_voltage in the same always block.
//
// $commit is optional for monitoring-only always blocks that never change
// the DAC.  Omitting it is safe — SPICE sources simply remain unchanged.
static PLI_INT32 commit_digital_outputs_calltf(PLI_BYTE8 *ud) {
    (void)ud;
    DBG(">> \n");
    state.dac_dirty = 1;
    DBG("$commit_digital_outputs: dac_dirty set — alters will run at next ng_send_data");
    return 0;
}

// ─────────────────────────────────────────────────────────
// Signal-map introspection VPI functions
// ─────────────────────────────────────────────────────────

// $spice_sync() → void
// Synchronizes Icarus and NGSpice at the current simulation time:
//   • advances SPICE to the current Icarus timestamp
//   • snapshots all analog signals into analog_voltages[]
//   • injects values into exposed Verilog reals (expose_analog_N in cfg)
//   • flushes any pending DAC alter commands
//   • unblocks NGSpice to continue
//
// Use this instead of $get_analog_voltage(0) for bootstrapping, and instead
// of bare $get_analog_voltage calls when you only need the sync/expose side
// effect and don't need to read a specific signal index.
//
// Idempotent within a single Icarus timestep: the second call at the same
// $time returns immediately without touching semaphores.
static PLI_INT32 spice_sync_calltf(PLI_BYTE8 *ud) {
    (void)ud;
    DBG(">> \n");

    //DBG("www  time=%+.10f  target=%.6g",state.sim_time_analog , state.t_icarus_target);

    ensure_spice_sync();   // result ignored — shutdown handled inside

    //DBG("www  time=%+.10f  target=%.6g",state.sim_time_analog , state.t_icarus_target);

    return 0;
}

// $analog_sig_count() → integer
// Returns number of saved analog vectors.
// Implicitly syncs on first call so sig_map is ready.
static PLI_INT32 analog_sig_count_calltf(PLI_BYTE8 *ud) {
    DBG(">> \n");
    (void)ud;
    ensure_spice_sync();
    vpiHandle systf = vpi_handle(vpiSysTfCall, NULL);
    s_vpi_value ret; ret.format = vpiIntVal;
    ret.value.integer = (PLI_INT32)sig_map.names.size();
    vpi_put_value(systf, &ret, NULL, vpiNoDelay);
    return 0;
}

// $analog_sig_name(index) → reg[255:0]  (packed 32-byte string)
// Implicitly syncs on first call so sig_map is ready.
static PLI_INT32 analog_sig_name_sizetf(PLI_BYTE8 *ud) {
    (void)ud; return 256;
}
static PLI_INT32 analog_sig_name_calltf(PLI_BYTE8 *ud) {
    (void)ud;
    DBG(">> \n");
    ensure_spice_sync();
    vpiHandle systf    = vpi_handle(vpiSysTfCall, NULL);
    vpiHandle arg_iter = vpi_iterate(vpiArgument, systf);
    vpiHandle arg      = vpi_scan(arg_iter);
    s_vpi_value val; val.format = vpiIntVal;
    vpi_get_value(arg, &val);
    int idx = val.value.integer;

    const char *name = "";
    if (idx >= 0 && idx < (int)sig_map.names.size())
        name = sig_map.names[idx].c_str();

    // Pack string into 256-bit vpiVectorVal (8 × 32-bit aval words).
    s_vpi_vecval vec[8];
    memset(vec, 0, sizeof(vec));
    size_t len = strlen(name); if (len > 32) len = 32;
    for (size_t i = 0; i < len; i++) {
        size_t bpos = 31 - i;
        vec[bpos/4].aval |= (PLI_UINT32)(unsigned char)name[i] << ((bpos%4)*8);
    }
    s_vpi_value ret; ret.format = vpiVectorVal; ret.value.vector = vec;
    vpi_put_value(systf, &ret, NULL, vpiNoDelay);
    vpi_free_object(arg_iter);
    return 0;
}




// $analog_sig_index("node_name") → integer  (-1 = not found)
// Case-insensitive lookup into sig_map.
// Implicitly syncs on first call so sig_map is ready — no need to call
// $spice_sync() or $get_analog_voltage(0) before this.
static PLI_INT32 analog_sig_index_calltf(PLI_BYTE8 *ud) {
    DBG(">> \n");
    (void)ud;
    ensure_spice_sync();
    vpiHandle systf    = vpi_handle(vpiSysTfCall, NULL);
    vpiHandle arg_iter = vpi_iterate(vpiArgument, systf);
    vpiHandle arg      = vpi_scan(arg_iter);
    s_vpi_value val; val.format = vpiStringVal;
    vpi_get_value(arg, &val);
    int found = val.value.str ? sig_map.index_of(val.value.str) : -1;
    s_vpi_value ret; ret.format = vpiIntVal;
    ret.value.integer = (PLI_INT32)found;
    vpi_put_value(systf, &ret, NULL, vpiNoDelay);
    vpi_free_object(arg_iter);
    return 0;
}

// ─────────────────────────────────────────────────────────
// Startup: called by Icarus before simulation begins
// ─────────────────────────────────────────────────────────
// forward declaration — defined after register_tasks
static PLI_INT32 ngspice_start_cb(p_cb_data cb_data);

static void register_tasks(void) {

    // Load config first — needed by ngspice_thread_func and pushback
    cfg_load("mixed_bridge.cfg");

    // Register $spice_sync() — zero-argument void task.
    // Synchronizes Icarus↔NGSpice, injects exposed signals, flushes DAC alters.
    // Bootstraps on first call — no $get_analog_voltage(0) needed in testbench.
    {
        s_vpi_systf_data tf;
        memset(&tf, 0, sizeof(tf));
        tf.type   = vpiSysTask;
        tf.tfname = "$spice_sync";
        tf.calltf = spice_sync_calltf;
        vpi_register_systf(&tf);
    }

    // Register $get_analog_voltage
    s_vpi_systf_data tf_get;
    memset(&tf_get, 0, sizeof(tf_get));
    tf_get.type        = vpiSysFunc;
    tf_get.sysfunctype = vpiRealFunc;
    tf_get.tfname      = "$get_analog_voltage";
    tf_get.calltf      = get_analog_voltage_calltf;
    tf_get.sizetf      = get_analog_voltage_sizetf;
    vpi_register_systf(&tf_get);

    // Register $set_digital_output  (store-only, no semaphore post)
    s_vpi_systf_data tf_set;
    memset(&tf_set, 0, sizeof(tf_set));
    tf_set.type   = vpiSysTask;
    tf_set.tfname = "$set_digital_output";
    tf_set.calltf = set_digital_output_calltf;
    vpi_register_systf(&tf_set);

    // Register $commit_digital_outputs  (posts exactly one digital_done token)
    {
        s_vpi_systf_data tf; memset(&tf, 0, sizeof(tf));
        tf.type   = vpiSysTask;
        tf.tfname = "$commit_digital_outputs";
        tf.calltf = commit_digital_outputs_calltf;
        vpi_register_systf(&tf);
    }

    // Register $analog_sig_count() → integer
    {
        s_vpi_systf_data tf; memset(&tf, 0, sizeof(tf));
        tf.type        = vpiSysFunc;
        tf.sysfunctype = vpiIntFunc;
        tf.tfname      = "$analog_sig_count";
        tf.calltf      = analog_sig_count_calltf;
        vpi_register_systf(&tf);
    }

    // Register $analog_sig_name(index) → reg[255:0]
    {
        s_vpi_systf_data tf; memset(&tf, 0, sizeof(tf));
        tf.type        = vpiSysFunc;
        tf.sysfunctype = vpiSizedFunc;   // vpiStringFunc does not exist
        tf.tfname      = "$analog_sig_name";
        tf.calltf      = analog_sig_name_calltf;
        tf.sizetf      = analog_sig_name_sizetf;
        vpi_register_systf(&tf);
    }

    // Register $analog_sig_index("name") → integer
    {
        s_vpi_systf_data tf; memset(&tf, 0, sizeof(tf));
        tf.type        = vpiSysFunc;
        tf.sysfunctype = vpiIntFunc;
        tf.tfname      = "$analog_sig_index";
        tf.calltf      = analog_sig_index_calltf;
        vpi_register_systf(&tf);
    }

    // Init shared state
    memset(&state, 0, sizeof(state));
    // last_handshake_icarus_time = 0: any t_icarus_now > 0 triggers blocking.
    // t_icarus_target = 0: bootstrap sentinel (let first ng_send_data through).
    // last_armed_target = 0: no handshake yet, CAUGHT UP printout suppressed.
    // gate_master_time = 0: no gate armed yet.
    pthread_mutex_init(&state.lock, NULL);
    pipesem_init(&state.sem_analog_done);
    pipesem_init(&state.sem_digital_done);

    // Startup banner — always on stderr so it appears regardless of DBG_BRIDGE.
    // NOTE: if you run  vvp -v -M . digital_sim.vvp 2>&1 > log  the 2>&1 must
    // come AFTER > to redirect stderr to the file too.  Use:
    //   vvp -v -M . digital_sim.vvp > digital_sim.log 2>&1
    fprintf(stderr, "\n[bridge] ============================================\n");
    fprintf(stderr, "[bridge] mixed_bridge VPI loaded — register_tasks()\n");
    fprintf(stderr, "[bridge] DBG_BRIDGE=%d\n", DBG_BRIDGE);
    fprintf(stderr, "[bridge] ============================================\n\n");
    fflush(stderr);

    // Register end-of-simulation callback for clean shutdown + .raw write
    {
        s_cb_data cbd;
        memset(&cbd, 0, sizeof(cbd));
        cbd.reason    = cbEndOfSimulation;
        cbd.cb_rtn    = end_of_sim_cb;
        cbd.user_data = NULL;
        vpi_register_cb(&cbd);
    }

    // ── Register vpiSimulationStart callback ──────────────
    // This fires when vvp actually starts simulation.
    // We must NOT call ngSpice_Init() here in register_tasks()
    // because vlog_startup_routines[] is called by dlopen()
    // during iverilog compilation — before any simulation runs.
    s_cb_data cb;
    memset(&cb, 0, sizeof(cb));
    cb.reason    = cbStartOfSimulation;
    cb.cb_rtn    = ngspice_start_cb;
    cb.obj       = NULL;
    cb.time      = NULL;
    cb.value     = NULL;
    vpi_register_cb(&cb);
}

// ─────────────────────────────────────────────────────────────────────────────
// CONFIG-DRIVEN DIGITAL CAPTURE  (watch_digital_N in mixed_bridge.cfg)
//
// For each watch_digital_N entry the bridge registers a cbValueChange callback
// on the named Verilog net/reg at cbStartOfSimulation.  Whenever that signal
// changes value the callback fires on the ICARUS THREAD (same thread as calltf)
// and updates state.digital_outputs[slot] + sets dac_dirty=1.
//
// ng_send_data picks up dac_dirty at the next handshake and runs
// "alter <spice_source> dc=<V>" — identical to the existing $commit path.
//
// Threading rules obeyed here:
//   • vpi_get_value():            SAFE — Icarus owns all VPI signal state
//   • state.digital_outputs[]:   protected by state.lock (NGSpice reads it)
//   • state.dac_dirty:           volatile int; write is effectively atomic on
//                                x86, but mutex covers it for correctness
//   • MUST NOT call pipesem_post() or any blocking primitive — doing so from
//     an active-region callback would deadlock Icarus against itself.
//
// No risk of infinite recursion: this callback only reads Verilog signals and
// writes to the bridge's own shared state — it never calls any VPI task or
// function that would trigger another Verilog event or re-enter the callback.
// ─────────────────────────────────────────────────────────────────────────────

// Callback for a whole parent register when individual vpiRegBit cbValueChange fails.
// user_data → ParentRegWatcher*. Reads the full word, extracts each mapped bit.
static PLI_INT32 on_parent_reg_change(p_cb_data cbd) {
    ParentRegWatcher *pw = reinterpret_cast<ParentRegWatcher *>(cbd->user_data)
;
    DBG(">> \n");
    if (!pw) return 0;

    // Read the full register value.
    int word = 0;
    if (cbd->value) {
        word = cbd->value->value.integer;
    } else {
        s_vpi_value v; v.format = vpiIntVal;
        vpi_get_value(pw->parent_h, &v);
        word = v.value.integer;
    }

    pthread_mutex_lock(&state.lock);
    for (auto &bm : pw->bits) {
        int bit = (word >> bm.bit_index) & 1;
        state.digital_outputs[bm.slot] = bit;
    }
    state.dac_dirty = 1;
    pthread_mutex_unlock(&state.lock);

    // Log the first bit change as a representative (avoids log spam).
    if (!pw->bits.empty()) {
        INFO("watch parent-reg '%s' changed → 0x%x  (%zu bits updated)  dac_dirty=1",
             pw->parent_path.c_str(), (unsigned)word, pw->bits.size());
    }
    return 0;
}

static PLI_INT32 on_watch_digital_change(p_cb_data cbd) {
    // user_data holds the pointer to the WatchEntry (stored in cfg.watch_entries,
    // which lives for the duration of the simulation).
    DBG(">> \n");
    WatchEntry *we = reinterpret_cast<WatchEntry *>(cbd->user_data);
    if (!we) return 0;

    // Read the new value from the callback's value struct.
    // For vpiRealVar signals (is_real=true) we registered vpiRealVal so the
    // double voltage is available directly — store it into real_watch_voltages[].
    // For all other types (net, reg, …) we registered vpiIntVal — read the
    // integer, mask to 1 bit, and store into digital_outputs[] as before.
    if (we->is_real) {
        double realval = 0.0;
        if (cbd->value) {
            realval = cbd->value->value.real;
        } else {
            // Fallback: read directly (should not happen if registered correctly)
            s_vpi_value v; v.format = vpiRealVal;
            vpi_get_value(we->handle, &v);
            realval = v.value.real;
        }
        INFO("watch_digital[%d] '%s' (real) changed → %g V  alter %s  dac_dirty will be set",
            we->slot, we->verilog_path.c_str(), realval, we->spice_source.c_str());
        int slot = we->slot;
        if (slot >= 0 && slot < 64) {
            pthread_mutex_lock(&state.lock);
            state.real_watch_voltages[slot] = realval;
            state.dac_dirty = 1;
            pthread_mutex_unlock(&state.lock);
        }
    } else {
        int newval = 0;
        if (cbd->value) {
            newval = cbd->value->value.integer;
        } else {
            // Fallback: read directly (should not happen if registered correctly)
            s_vpi_value v; v.format = vpiIntVal;
            vpi_get_value(we->handle, &v);
            newval = v.value.integer;
        }
        // For 1-bit signals the integer is 0 or 1.  For wider buses the caller
        // can map individual bits via separate watch_digital_N entries using
        // bit-select paths like "tb.dut.sar_bits[7]", each giving a 0/1 integer.
        int bit = newval & 1;
        INFO("watch_digital[%d] '%s' changed → %d  alter %s  dac_dirty will be set",
            we->slot, we->verilog_path.c_str(), bit, we->spice_source.c_str());
        pthread_mutex_lock(&state.lock);
        state.digital_outputs[we->slot] = bit;
        state.dac_dirty = 1;
        pthread_mutex_unlock(&state.lock);
    }

    return 0;  // never block, never post semaphores
}

// Called from ngspice_start_cb after time precision is known.

// Resolves each watch_digital_N Verilog path to a vpiHandle and registers
// a persistent cbValueChange.  Also resolves expose_analog_N real handles.
// Errors are non-fatal.
static void register_watch_callbacks(void) {
    DBG(">>\n");
    // ── Enumerate top-level VPI scopes so user can verify hierarchy paths ───
    // This runs every simulation start and prints the correct prefix for all
    // watch_digital_N / expose_log_N hierarchical paths in mixed_bridge.cfg.
    // If ANY watch_digital_N reports "not found", compare the printed scope names
    // against the prefix used in the config.
    {
        fprintf(stderr, "[bridge watch] VPI top-level scopes (use these as path prefix):\n");
        vpiHandle top_iter = vpi_iterate(vpiModule, NULL);
        if (top_iter) {
            vpiHandle scope;
            while ((scope = vpi_scan(top_iter)) != NULL) {
                const char *name = vpi_get_str(vpiFullName, scope);
                const char *type = vpi_get_str(vpiDefName, scope);
                fprintf(stderr, "[bridge watch]   scope: %-30s  (module: %s)\n",
                        name ? name : "?", type ? type : "?");
                // Print one level of children so user sees "dut" etc.
                vpiHandle child_iter = vpi_iterate(vpiModule, scope);
                if (child_iter) {
                    vpiHandle child;
                    while ((child = vpi_scan(child_iter)) != NULL) {
                        const char *cname = vpi_get_str(vpiFullName, child);
                        const char *ctype = vpi_get_str(vpiDefName, child);
                        fprintf(stderr, "[bridge watch]     child: %-28s  (module: %s)\n",
                                cname ? cname : "?", ctype ? ctype : "?");
                    }
                }
            }
        } else {
            fprintf(stderr, "[bridge watch]   (vpi_iterate(vpiModule) returned NULL)\n");
        }
        fflush(stderr);
    }

    // ── watch_digital_N ───────────────────────────────────────────────────
    if (!cfg.watch_entries.empty()) {
        fprintf(stderr, "[bridge watch] registering %zu cbValueChange watcher(s)\n",
                cfg.watch_entries.size());
    }

    // ── parent-reg fallback map: parent_path → index into g_parent_reg_watchers ──
    // Reserve upfront so push_back never reallocates while we hold indices.
    // (Callbacks store &pw pointers; reallocation would invalidate them.)
    g_parent_reg_watchers.reserve(cfg.watch_entries.size());
    std::map<std::string, int> parent_watcher_idx;

    for (auto &we : cfg.watch_entries) {
        // vpi_handle_by_name works for nets and 1-bit regs, but Icarus does NOT
        // support [N] bit-select syntax in the path string for multi-bit regs.
        // "tb_mixed.dut.sar_bits[7]" fails even though the path is correct.
        // Fallback: strip [N], look up the parent reg, then vpi_handle_by_index(reg, N).
        vpiHandle h = vpi_handle_by_name(
                const_cast<char *>(we.verilog_path.c_str()), NULL);

        // Track whether we resolved a bit-select (so we know the bit_index later).
        int resolved_bit_index = -1;
        std::string resolved_parent_path;
        vpiHandle   resolved_parent_h = nullptr;

        if (!h) {
            // ── Bit-select fallback for multi-bit regs ──────────────────────
            // Parse trailing [N] from path, e.g. "tb_mixed.dut.sar_bits[7]"
            const std::string &path = we.verilog_path;
            auto lbr = path.rfind('[');
            auto rbr = path.rfind(']');
            int bit_index = -1;
            if (lbr != std::string::npos && rbr == path.size()-1 && rbr > lbr) {
                try { bit_index = std::stoi(path.substr(lbr+1, rbr-lbr-1)); }
                catch (...) {}
            }
            if (bit_index >= 0) {
                std::string parent_path = path.substr(0, lbr);
                vpiHandle parent = vpi_handle_by_name(
                        const_cast<char*>(parent_path.c_str()), NULL);
                if (parent) {
                    int ptype = vpi_get(vpiType, parent);
                    int psize = vpi_get(vpiSize, parent);
                    h = vpi_handle_by_index(parent, bit_index);
                    if (h) {
                        fprintf(stderr, "[bridge watch]   [%d] bit-select fallback OK: "
                                "'%s' type=%d size=%d bit[%d] -> type=%d\n",
                                we.slot, parent_path.c_str(), ptype, psize,
                                bit_index, vpi_get(vpiType, h));
                        resolved_bit_index  = bit_index;
                        resolved_parent_path = parent_path;
                        resolved_parent_h   = parent;
                    } else {
                        fprintf(stderr, "[bridge watch] WARNING: watch_digital_%d: "
                                "vpi_handle_by_index('%s', %d) failed "
                                "(parent type=%d size=%d)\n",
                                we.slot, parent_path.c_str(), bit_index, ptype, psize);
                    }
                } else {
                    fprintf(stderr, "[bridge watch] WARNING: watch_digital_%d: "
                            "parent '%s' not found after stripping [%d]\n",
                            we.slot, parent_path.c_str(), bit_index);
                }
            }
            if (!h) {
                fprintf(stderr, "[bridge watch] WARNING: watch_digital_%d: "
                        "'%s' not found — skipping\n",
                        we.slot, we.verilog_path.c_str());
                continue;
            }
        }
        we.handle = h;

        // Verify the handle is a readable type and detect vpiRealVar (type 47).
        int obj_type = vpi_get(vpiType, h);
        bool is_real_var = (obj_type == vpiRealVar);

        if (!is_real_var &&
            obj_type != vpiNet && obj_type != vpiReg &&
            obj_type != vpiNetBit && obj_type != vpiRegBit &&
            obj_type != vpiIntegerVar && obj_type != vpiPartSelect) {
            fprintf(stderr, "[bridge watch] WARNING: watch_digital_%d: "
                    "'%s' has unexpected VPI type %d — registering anyway\n",
                    we.slot, we.verilog_path.c_str(), obj_type);
        }

        // Mark the WatchEntry so on_watch_digital_change and flush_dac_alters
        // treat this signal as a continuous real voltage, not a binary 0/1 bit.
        if (is_real_var) {
            we.is_real = true;
            fprintf(stderr, "[bridge watch]   [%d] '%s' is vpiRealVar — "
                    "real voltage will be injected directly to alter %s\n",
                    we.slot, we.verilog_path.c_str(), we.spice_source.c_str());
        }

        // s_vpi_value: ask Icarus to fill cbd->value on each value-change fire.
        // Real variables: use vpiRealVal so the double is ready in the callback.
        // All other types: use vpiIntVal (0/1 for nets and regs).
        s_vpi_value  val;  memset(&val,  0, sizeof(val));
        val.format = is_real_var ? vpiRealVal : vpiIntVal;


        // Time is not needed in the callback — suppress it to save overhead.
        s_vpi_time   time; memset(&time, 0, sizeof(time));
        time.type = vpiSuppressTime;

        s_cb_data cbd; memset(&cbd, 0, sizeof(cbd));
        cbd.reason    = cbValueChange;
        cbd.cb_rtn    = on_watch_digital_change;
        cbd.obj       = h;
        cbd.time      = &time;
        cbd.value     = &val;
        cbd.user_data = reinterpret_cast<PLI_BYTE8 *>(&we);  // pointer to WatchEntry

        vpiHandle cb_h = vpi_register_cb(&cbd);
        if (!cb_h) {
            fprintf(stderr, "[bridge watch] WARNING: watch_digital_%d: "
                    "vpi_register_cb failed for '%s'\n",
                    we.slot, we.verilog_path.c_str());

            // ── Parent-reg fallback ────────────────────────────────────────
            // Icarus refuses cbValueChange on vpiRegBit (type=49).
            // Register on the PARENT vpiReg instead; one callback covers all
            // bit-select entries on the same register.
            if (resolved_bit_index >= 0 && resolved_parent_h) {
                auto it = parent_watcher_idx.find(resolved_parent_path);
                if (it == parent_watcher_idx.end()) {
                    // First time we see this parent — create a new watcher.
                    ParentRegWatcher pw;
                    pw.parent_path = resolved_parent_path;
                    pw.parent_h    = resolved_parent_h;
                    g_parent_reg_watchers.push_back(pw);
                    int idx = (int)g_parent_reg_watchers.size() - 1;
                    parent_watcher_idx[resolved_parent_path] = idx;
                    it = parent_watcher_idx.find(resolved_parent_path);
                }
                int idx = it->second;
                BitMapping bm;
                bm.slot      = we.slot;
                bm.bit_index = resolved_bit_index;
                g_parent_reg_watchers[idx].bits.push_back(bm);
                fprintf(stderr, "[bridge watch]   [%d] parent-reg fallback: "
                        "'%s' bit[%d] -> slot %d -> alter %s\n",
                        we.slot, resolved_parent_path.c_str(),
                        resolved_bit_index, we.slot, we.spice_source.c_str());
            }
            continue;
        }
        // We don't need the callback handle after registration (it persists
        // until simulation ends).  Free the handle object to avoid a handle leak.
        vpi_free_object(cb_h);

        fprintf(stderr, "[bridge watch]   [%d] '%s' (type=%d) -> alter %s\n",
                we.slot, we.verilog_path.c_str(), obj_type,
                we.spice_source.c_str());
    }

    // ── Register parent-reg callbacks (one per unique parent reg) ──────────
    // Each covers all bit-select entries that failed individual cbValueChange.
    for (auto &pw : g_parent_reg_watchers) {
        s_vpi_value  val;  memset(&val,  0, sizeof(val));
        val.format = vpiIntVal;
        s_vpi_time   tm;   memset(&tm,   0, sizeof(tm));
        tm.type = vpiSuppressTime;
        s_cb_data cbd; memset(&cbd, 0, sizeof(cbd));
        cbd.reason    = cbValueChange;
        cbd.cb_rtn    = on_parent_reg_change;
        cbd.obj       = pw.parent_h;
        cbd.time      = &tm;
        cbd.value     = &val;
        cbd.user_data = reinterpret_cast<PLI_BYTE8 *>(&pw);

        vpiHandle cb_h = vpi_register_cb(&cbd);
        if (!cb_h) {
            fprintf(stderr, "[bridge watch] WARNING: parent-reg cbValueChange also failed "
                    "for '%s' — DAC updates for these bits will be missed!\n",
                    pw.parent_path.c_str());
        } else {
            vpi_free_object(cb_h);
            fprintf(stderr, "[bridge watch]   parent-reg '%s' registered OK "
                    "(%zu bit(s) covered)\n",
                    pw.parent_path.c_str(), pw.bits.size());
        }
    }

    // ── expose_analog_N: resolve real variable handles ──────────────────────
    // verilog_name is always a full hierarchical path (e.g. "tb_mixed.dut.Vout_plus").
    // No bridge_analog_signals.v shim — single compile command always works.
    if (!cfg.expose_entries.empty()) {
        fprintf(stderr, "[bridge expose] resolving %zu handle(s)\n",
                cfg.expose_entries.size());
        for (auto &ee : cfg.expose_entries) {
            vpiHandle h = vpi_handle_by_name(
                    const_cast<char *>(ee.verilog_name.c_str()), NULL);
            if (!h) {
	        DBG("www\n");
                fprintf(stderr, "[bridge expose] WARNING: '%s' not found — "
                        "does that real var exist in the design?\n",
                        ee.verilog_name.c_str());
	    }
            else {
                ee.handle = h;
                fprintf(stderr, "[bridge expose]   resolved %s\n",
                        ee.verilog_name.c_str());
            }
        }
    }

    // ── Resolve analog_event Verilog variable handles ────────────────────────
    for (auto &ae : cfg.analog_events) {
        if (!ae.verilog_time_var.empty()) {
            ae.verilog_time_h = vpi_handle_by_name(
                const_cast<char*>(ae.verilog_time_var.c_str()), NULL);
            if (!ae.verilog_time_h)
                fprintf(stderr, "[bridge sentinel] WARNING: time_var '%s' not found\n",
                        ae.verilog_time_var.c_str());
            else
                fprintf(stderr, "[bridge sentinel] event[%d] time_var resolved: %s\n",
                        ae.id, ae.verilog_time_var.c_str());
        }
        if (!ae.verilog_id_var.empty()) {
            ae.verilog_id_h = vpi_handle_by_name(
                const_cast<char*>(ae.verilog_id_var.c_str()), NULL);
            if (!ae.verilog_id_h)
                fprintf(stderr, "[bridge sentinel] WARNING: id_var '%s' not found\n",
                        ae.verilog_id_var.c_str());
            else
                fprintf(stderr, "[bridge sentinel] event[%d] id_var resolved: %s\n",
                        ae.id, ae.verilog_id_var.c_str());
        }
    }

    // ── Snapshot initial values of all watch_digital handles ─────────────────
    //
    // Problem: if a Verilog signal is initialised at declaration time
    //   (e.g.  reg bbb = 1;   real VI = 0.64;)
    // and is never assigned again, Icarus never fires a cbValueChange for it.
    // flush_dac_alters() would therefore leave the corresponding SPICE vsource
    // at its netlist default (usually 0 V) for the entire simulation.
    //
    // Fix: after all handles are resolved and callbacks registered, do one
    // unconditional vpi_get_value() on every resolved watch handle and pre-load
    // digital_outputs[] / real_watch_voltages[] exactly as the callback would.
    // dac_dirty is set so the values are flushed on the very first handshake.
    //
    // This is safe here (cbStartOfSimulation): all elaboration is complete,
    // initial-block assignments that execute at time-0 have NOT yet run
    // (they run in the Active region at $time==0, which comes after this
    // callback).  However, static initialisers ("reg bbb = 1") ARE visible
    // because they are part of elaboration.  For signals that also receive a
    // time-0 assignment the cbValueChange will fire normally and overwrite
    // our snapshot — no double-counting.
    {
        int snapped = 0;
        for (auto &we : cfg.watch_entries) {
            if (!we.handle) continue;   // unresolved — skip
            if (we.is_real) {
                s_vpi_value v; v.format = vpiRealVal;
                vpi_get_value(we.handle, &v);
                double realval = v.value.real;
                int slot = we.slot;
                if (slot >= 0 && slot < 64) {
                    state.real_watch_voltages[slot] = realval;
                    fprintf(stderr, "[bridge watch] initial snapshot: "
                            "slot %d  '%s' (real) = %g V -> alter %s\n",
                            slot, we.verilog_path.c_str(), realval,
                            we.spice_source.c_str());
                    snapped++;
                }
            } else {
                s_vpi_value v; v.format = vpiIntVal;
                vpi_get_value(we.handle, &v);
                int bit = v.value.integer & 1;
                int slot = we.slot;
                if (slot >= 0 && slot < 16) {
                    state.digital_outputs[slot] = bit;
                    fprintf(stderr, "[bridge watch] initial snapshot: "
                            "slot %d  '%s' = %d -> alter %s\n",
                            slot, we.verilog_path.c_str(), bit,
                            we.spice_source.c_str());
                    snapped++;
                }
            }
        }
        if (snapped > 0) {
            pthread_mutex_lock(&state.lock);
            state.dac_dirty = 1;
            pthread_mutex_unlock(&state.lock);
            fprintf(stderr, "[bridge watch] initial snapshot: %d signal(s) "
                    "pre-loaded into DAC state  dac_dirty=1\n", snapped);
        }
    }
}

//  NGSpice init — called at simulation start, not compile time 
static PLI_INT32 ngspice_start_cb(p_cb_data cb_data) {
    (void)cb_data;
    DBG(">> %s:%d\n",__FUNCTION__,__LINE__);

    // Query Icarus simulation time precision so vpiSimTime ticks can be
    // converted to seconds unambiguously.  vpiTimePrecision returns an
    // integer exponent: -12 means 1ps, -9 means 1ns, -15 means 1fs, etc.
    // We must query it HERE (not at register_tasks time) because the
    // timescale is not yet resolved when vlog_startup_routines[] fires.
    {
        int prec = vpi_get(vpiTimePrecision, NULL);  // e.g. -12 for 1ps
        state.tick_to_sec = pow(10.0, (double)prec); // 1e-12 for 1ps
        // Display unit: pick the coarsest unit that represents the precision.
        if      (prec >= -6)  { state.disp_scale = 1e6;  state.disp_unit = "us"; }
        else if (prec >= -9)  { state.disp_scale = 1e9;  state.disp_unit = "ns"; }
        else if (prec >= -12) { state.disp_scale = 1e9;  state.disp_unit = "ns"; }
        else                  { state.disp_scale = 1e12; state.disp_unit = "ps"; }
        fprintf(stderr, "[bridge] Icarus time precision: 1e%d s  "
                "(tick_to_sec=%.4g  display=%s prec=%d)\n",
                prec, state.tick_to_sec, state.disp_unit, prec);
        fflush(stderr);
    }

    // Register cbValueChange watchers for all watch_digital_N config entries.
    // Done here (cbStartOfSimulation) so the Verilog hierarchy is fully elaborated
    // and vpi_handle_by_name() can resolve all signal paths.
    register_watch_callbacks();

    int ret = ngSpice_Init(
        ng_send_char,
        ng_send_stat,
        ng_exit,
        ng_send_data,
        ng_send_init_data,
        NULL,
        NULL
    );

    if (ret != 0) {
        fprintf(stderr, "[mixed_bridge] ngSpice_Init failed: %d\n", ret);
        vpi_control(vpiFinish, 1);
        return 0;
    }

    if (pthread_create(&ngspice_thread, NULL, ngspice_thread_func, NULL) != 0) {
        perror("[mixed_bridge] pthread_create");
        vpi_control(vpiFinish, 1);
        return 0;
    }

    fprintf(stderr, "[mixed_bridge] NGSpice initialized and running\n");
    return 0;
}

void (*vlog_startup_routines[])(void) = {
    register_tasks,
    NULL
};

} // extern "C"
