/*==============================================================================
File: InputCapture.c 
==============================================================================*/
//#define TEST_INPUT_CAPTURE
/*---------------------------Dependencies-------------------------------------*/
#include "./InputCapture.h"
#include "./PPS.h"
#include "../../src/device_robot_motor.h"
#include <limits.h>           // for UINT_MAX macro
#include <stdbool.h>      // for 'bool' boolean data type
#include "stdhdr.h"
#include "p24FJ256GB106.h"
#include "../speed_ctrl.h"   // 20008: edge ring for the multi-edge speed estimate

#define NO                    0
#define YES                   (!NO)

#define FN_IC1						4
#define FN_IC2						5
#define FN_IC3						6


/*---------------------------Macros-------------------------------------------*/
#define US_PER_TICK               16.0      // microseconds per timer tick

// time_per_tick = ((f_osc/2)/prescaler)^-1 => ((32MHz/2)/256)^-1 => 16us
//#define TICKS_PER_MS              63        // 62.5 actually

#define T4_TICKS_PER_MS           4        // milliseconds per timer4 tick 
                                           // TODO: IS THIS RIGHT????

#define STALL_PROTECTION_CYCLES     5    // number of tacho commutations required in a constant direction before 
                                          // ISR will actually return period read (useful because motor stalls cause fast oscillations
                                          // of TACHO and DIRO signals!!!!!!!!!!!)

/*---------------------------Helper Function Prototypes-----------------------*/
static void InitTimer4(void);
static void InitIC1(const uint8_t RPn);
static void InitIC2(const uint8_t RPn);
static void InitIC3(const uint8_t RPn);
static void InitIC4(const uint8_t RPn);
static void InitIC5(const uint8_t RPn);
static void InitIC6(const uint8_t RPn);
static void InitIC7(const uint8_t RPn);
static void InitIC8(const uint8_t RPn);
static void InitIC9(const uint8_t RPn);

void IC1_ISR(void);
void IC2_ISR(void);

/*---------------------------Module Variables---------------------------------*/
static volatile bool is_timer3_running = NO;
static volatile uint8_t RPns[MAX_NUM_IC_PINS] = {0};
static volatile uint32_t timeouts[MAX_NUM_IC_PINS] = {0}; // in units of [ms]
static volatile uint32_t elapsed_times[MAX_NUM_IC_PINS] = {0};
static volatile uint16_t periods[MAX_NUM_IC_PINS] = {0};
static volatile int measuredMotorDirection[2] = {0};
static volatile uint32_t time = 0;  // running number of timer3 ticks
// F4: set by the IC ISRs on every captured edge (8-bit store = atomic); the
// main loop clears elapsed_times[] when it sees the flag. Replaces the ISR's
// "elapsed_times[i] = 0" which raced with the main loop's 32-bit
// read-modify-write "elapsed_times[i] += delta" (spurious zero-speed blips).
static volatile uint8_t edge_seen[MAX_NUM_IC_PINS] = {0};
// 20008: capture times of the edges accepted as periods (drive tachs only)
static volatile sc_ring_t edge_ring[2];
// 20009 (docs/closed-loop.md): direction-filter
// diagnostics and the optional one-edge DIRO glitch rule (drive tachs only).
//  ic_dir_changes: DIRO changes seen by the ISR (each one blanks the period
//                  for STALL_PROTECTION_CYCLES edges), wraps
//  ic_dir_glitches: DIRO changes that lasted one edge and were treated as a
//                  glitch (only with ic_dir_glitch_tol), wraps
//  ic_dir_glitch_tol: set by the main loop from CL_FLAGS bit 3 (SC_FL_DIRGLITCH)
//  ic_dir_pend/_t: an edge whose DIRO differs, held until the next edge shows
//                  whether the change is real (2 edges) or a glitch (1 edge)
static volatile uint16_t ic_dir_changes[2] = {0, 0};
static volatile uint16_t ic_dir_glitches[2] = {0, 0};
static volatile uint8_t  ic_dir_glitch_tol = 0;
static volatile uint8_t  ic_dir_pend[2] = {0, 0};
static volatile uint16_t ic_dir_pend_t[2] = {0, 0};
// 20009: Timer4 ticks since the last edge of any kind (filtered ones too),
// NOT reset by the stale timeout as elapsed_times[] is; saturates.  Main loop only.
static uint32_t ic_edge_age[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
// 20009:
//  ic_pos:       net hall steps, +1 per edge with DIRO 0, -1 per edge with DIRO 1, every
//                edge (filtered ones too); wraps.  A rocking (chattering) rotor nets 0, so
//                the controller's progress guard sees only real travel.  ISR writes, main
//                loop reads (16-bit, atomic).
//  ic_prog_seen: set by the ISR on a net-step progress edge (CL_FLAGS bit 3 only)
//  ic_prog_age:  Timer4 ticks since the last progress edge, saturates; main loop only.
//                With bit 3 a side that only rocks keeps resetting elapsed_times[], so
//                the stale timeout never fired and the 16-bit ring age in sc_est wrapped
//                after 1.05 s (an old full-speed reading came back every 1.05 s).  The
//                stale timeout now also runs on this age (bit 3 only).
#define IC_POS 1                  // 20009 (host tests: the ISR has the position count)
// 20009: interrupts off / on around a short main-loop test-and-write (IC_UpdatePeriods).
// DISI covers priorities 1..6 (the IC ISRs); DISICNT = 0 ends it, as in IC_edges.  Host
// builds of the extracted code (tools/hosttest) have no interrupts.
#if defined(__XC16__) || defined(__C30__)
#define IC_IRQ_HOLD()    __builtin_disi(0x3FFF)
#define IC_IRQ_RELEASE() (DISICNT = 0)
#else
#define IC_IRQ_HOLD()
#define IC_IRQ_RELEASE()
#endif
static volatile uint16_t ic_pos[2] = {0, 0};
static volatile uint8_t  ic_prog_seen[2] = {0, 0};
static uint32_t ic_prog_age[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};

// 20009: an edge in the measured direction, outside the filter: the
// accepted-period path of the ISRs, shared so the glitch rule can replay a
// held edge.  ISR context only.
static void ic_edge_accept(uint8_t i, uint16_t current_value, uint16_t *last_value) {
  unsigned int newvalue;
  if (*last_value < current_value) newvalue = (current_value - *last_value);
  else newvalue = ((UINT_MAX - *last_value) + current_value);
  if (newvalue == 0) newvalue = UINT_MAX;
  ic_prog_seen[i] = 1;                                 // 20009
  if (periods[i] == UINT_MAX - 1) { periods[i] = UINT_MAX; sc_ring_reset(&edge_ring[i]); sc_ring_push(&edge_ring[i], current_value); }
  else { periods[i] = newvalue; sc_ring_push(&edge_ring[i], current_value); }
  *last_value = current_value;
}

// 20009 (docs/closed-loop.md): the net-step rule, CL_FLAGS
// bit 3 (SC_FL_DIRGLITCH).  Each TACHO edge is one hall transition and DIRO is the
// direction of that transition (A3931), so on the ground a loaded, slowly turning
// motor that rocks back and forth gives extra edge pairs close together: one
// against the travel direction, one back.  A "one-edge glitch" rule in a development
// image accepted both as forward periods (two short intervals -> readings of 3 m/s on a test robot),
// and the 20008 filter blanked 5 edges per flicker (readings of 0).  Here an edge
// against the measured direction is a step back; the next edges in the measured
// direction cancel those steps first and give no interval.  Only an edge that is
// real progress gives an interval, measured from the last progress edge, so an
// interval that spans a rock counts exactly one net step.  A reversal is believed
// after ic_rev_n() net steps against the measured direction (fewer when the
// setpoint asks for that direction).  Returns 1 when the edge was handled here
// (always, with the rule on); 0 = 20008 logic.
//  ic_back:    net steps against the measured direction, not cancelled yet
//  ic_sp_diro: the DIRO level the setpoint asks for, 0xFF = none (main loop)
static volatile uint8_t ic_back[2] = {0, 0};
static volatile uint8_t ic_sp_diro[2] = {0xFF, 0xFF};
// 20009: after a reversal the first progress
// edges give no interval, only a new reference.  The rotor's first steps after a
// reversal are faster than the track (gear lash): on the ground the first reading
// after 12 of 88 reversal starts was 0.11..0.15 m/s at a 0.06 m/s setpoint, never
// with the 20008 filter (5 blanked edges).  Two reversal edges + 3 skipped = the
// first interval from the 6th edge, as the 20008 filter (7th).
//  ic_skip: progress edges still to skip after the last reversal
#define IC_REV_SKIP         3
static volatile uint8_t ic_skip[2] = {0, 0};
#define IC_REV_N_SP_AGREES  2   // the setpoint asks for the new direction
#define IC_REV_N_NO_SP      3   // no setpoint
#define IC_REV_N_SP_AGAINST 6   // the setpoint still asks for the old direction
static uint8_t ic_rev_n(uint8_t i, int dir) {
  uint8_t s = ic_sp_diro[i];
  if (s == 0xFF) return IC_REV_N_NO_SP;
  return (uint8_t)((int)s == dir ? IC_REV_N_SP_AGREES : IC_REV_N_SP_AGAINST);
}
static uint8_t ic_dir_glitch(uint8_t i, int dir, int prot, uint16_t current_value, uint16_t *last_value) {
  (void)prot;
  if (!ic_dir_glitch_tol) { ic_back[i] = 0; ic_dir_pend[i] = 0; ic_skip[i] = 0; return 0; }
  if (dir == measuredMotorDirection[i]) {
    if (ic_back[i]) {                // the rotor comes back: no interval
      ic_back[i]--;
      ic_dir_glitches[i]++;          // reg 249/251 hi: rock edges cancelled
      return 1;
    }
    if (ic_skip[i]) {                // progress right after a reversal: reference only
      ic_skip[i]--;
      ic_prog_seen[i] = 1;           // travel in the new direction (no interval yet)
      periods[i] = UINT_MAX;
      *last_value = current_value;
      sc_ring_reset(&edge_ring[i]);
      sc_ring_push(&edge_ring[i], current_value);
      return 1;
    }
    ic_edge_accept(i, current_value, last_value);   // progress
    return 1;
  }
  if (ic_back[i] == 0u) ic_dir_changes[i]++;        // reg 249/251 lo: rocks / reversals started
  if (ic_back[i] < 255u) ic_back[i]++;
  if (ic_back[i] >= ic_rev_n(i, dir)) {             // a real reversal
    measuredMotorDirection[i] = dir;
    ic_back[i] = 0;
    ic_prog_seen[i] = 1;
    ic_skip[i] = IC_REV_SKIP;
    periods[i] = UINT_MAX;
    *last_value = current_value;
    sc_ring_reset(&edge_ring[i]);
    sc_ring_push(&edge_ring[i], current_value);
  }
  return 1;
}

/*---------------------------Test Harness-------------------------------------*/
#ifdef TEST_INPUT_CAPTURE
#include "./ConfigurationBits.h"

int main(void) {
  uint8_t RPn = 27;
  uint8_t timeout = 10; // [ms]
  IC_Init(kIC01, RPn, timeout);
  
  float my_square_wave_period;
	while (1) {
	  Delay(1000);
	  IC_UpdatePeriods();
	  my_square_wave_period = IC_period(module);
	}

	return 0;
}
#endif

/*---------------------------Interrupt Service Routines (ISRs)----------------*/
void T4_ISR(void) {
  _T4IF = 0;  // clear the source of the interrupt
  time++;
}


void IC1_ISR(void) {
  _IC1IF = 0;                      // clear the source of the interrupt
  edge_seen[0] = 1;                // F4: was elapsed_times[0] = 0 (raced with main loop)
  
  static uint16_t last_value = 0;
  static int protectionTimeout = 0;
  uint16_t current_value = IC1BUF; // current running Timer3 tick value
                                   // (you must subtract off last value)
  
	// handle rollover, remove old 
  int recentMotorDirReading = M1_DIRO;
  if (recentMotorDirReading) ic_pos[0]--; else ic_pos[0]++;   // 20009: net hall steps
  if (ic_dir_glitch(0, recentMotorDirReading, protectionTimeout, current_value, &last_value)) return;   // 20009
  if(recentMotorDirReading == measuredMotorDirection[0] && protectionTimeout==0){
    
    unsigned int newvalue = UINT_MAX;

    if (last_value < current_value) newvalue = (current_value - last_value);
    else newvalue = ((UINT_MAX - last_value) + current_value);


    if(newvalue==0) newvalue = UINT_MAX;
    // F4: after a stale timeout (65534) last_value is from an old edge (Timer5
    // wraps every ~1.05 s), so this interval is meaningless: report 65535 (also
    // 0 RPM in GetRPM) for this edge and measure from the next one.
    if(periods[0] == UINT_MAX - 1) { periods[0] = UINT_MAX; sc_ring_reset(&edge_ring[0]); sc_ring_push(&edge_ring[0], current_value); }  // 20008: ring restarts here  // still 0 RPM; next edge measures
    else { periods[0] = newvalue; sc_ring_push(&edge_ring[0], current_value); }  // 20008
    last_value = current_value;
    
  }
  else{
    // direction change: 5-edge filter; filtered edge: count down
    if(recentMotorDirReading != measuredMotorDirection[0]) { protectionTimeout = STALL_PROTECTION_CYCLES; ic_dir_changes[0]++; }  // 20009: counted
    else protectionTimeout--;
    periods[0]= UINT_MAX;
    // 20008 rc2: this edge becomes the reference for the next interval.
    // Before, last_value stayed at the last accepted edge (before the stop
    // or the reversal), so the first edge accepted after the filter
    // reported (now - that edge) mod 2^16: any value, e.g. 32 ticks after
    // a pause near a multiple of the 1.05 s Timer5 wrap (39 000 ERPM); the
    // multi-edge estimate then held it until the stale timeout.
    last_value = current_value;
    sc_ring_reset(&edge_ring[0]);
    sc_ring_push(&edge_ring[0], current_value);
  }
  measuredMotorDirection[0] = recentMotorDirReading;
}


void IC2_ISR(void) {
  _IC2IF = 0;
  edge_seen[1] = 1;                // F4: was elapsed_times[1] = 0 (raced with main loop)
  
  static uint16_t last_value = 0;
  static int protectionTimeout = 0;
  uint16_t current_value = IC2BUF;

  // handle rollover, remove old
  int recentMotorDirReading = M2_DIRO;
  if (recentMotorDirReading) ic_pos[1]--; else ic_pos[1]++;   // 20009: net hall steps
  if (ic_dir_glitch(1, recentMotorDirReading, protectionTimeout, current_value, &last_value)) return;   // 20009
  if(recentMotorDirReading == measuredMotorDirection[1] && protectionTimeout==0){
    
    unsigned int newvalue = UINT_MAX;

    if (last_value < current_value) newvalue = ((current_value - last_value));
    else newvalue = ((UINT_MAX - last_value) + current_value);


    if (newvalue==0) newvalue = UINT_MAX;
    // F4: first edge after a stale timeout: interval unknown, keep "stopped"
    if(periods[1] == UINT_MAX - 1) { periods[1] = UINT_MAX; sc_ring_reset(&edge_ring[1]); sc_ring_push(&edge_ring[1], current_value); }  // 20008: ring restarts here  // still 0 RPM; next edge measures
    else { periods[1] = newvalue; sc_ring_push(&edge_ring[1], current_value); }  // 20008
    last_value = current_value;
  }
  else{
    if(recentMotorDirReading != measuredMotorDirection[1]) { protectionTimeout = STALL_PROTECTION_CYCLES; ic_dir_changes[1]++; }  // 20009: counted
    else protectionTimeout--;
    periods[1] = UINT_MAX;
    last_value = current_value;     // 20008 rc2: as in IC1_ISR
    sc_ring_reset(&edge_ring[1]);
    sc_ring_push(&edge_ring[1], current_value);
  }
  measuredMotorDirection[1] = recentMotorDirReading;
}


/*void __attribute__((__interrupt__, auto_psv)) _IC3Interrupt(void) {
  _IC3IF = 0;
  elapsed_times[2] = 0;

  static uint16_t last_value = 0;
  uint16_t current_value = IC3BUF;
  
  if (last_value < current_value) periods[2] = current_value - last_value;
  else periods[2] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC4Interrupt(void) {
  _IC4IF = 0;
  elapsed_times[3] = 0;
  
  static uint16_t last_value = 0;
  uint16_t current_value = IC4BUF;
  
  if (last_value < current_value) periods[3] = current_value - last_value;
  else periods[3] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC5Interrupt(void) {
  _IC5IF = 0;
  elapsed_times[4] = 0;
  
  static uint16_t last_value = 0;
  uint16_t current_value = IC5BUF;
  
  if (last_value < current_value) periods[4] = current_value - last_value;
  else periods[4] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC6Interrupt(void) {
  _IC6IF = 0;
  elapsed_times[5] = 0;

  static uint16_t last_value = 0;
  uint16_t current_value = IC6BUF;
  
  if (last_value < current_value) periods[5] = current_value - last_value;
  else periods[5] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC7Interrupt(void) {
  _IC7IF = 0;
  elapsed_times[6] = 0;
  
  static uint16_t last_value = 0;
  uint16_t current_value = IC7BUF;
  
  if (last_value < current_value) periods[6] = current_value - last_value;
  else periods[6] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC8Interrupt(void) {
  _IC8IF = 0;
  elapsed_times[7] = 0;

  static uint16_t last_value = 0;
  uint16_t current_value = IC8BUF;
  
  if (last_value < current_value) periods[7] = current_value - last_value;
  else periods[7] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}


void __attribute__((__interrupt__, auto_psv)) _IC9Interrupt(void) {
  _IC9IF = 0;
  elapsed_times[8] = 0;

  static uint16_t last_value = 0;
  uint16_t current_value = IC9BUF;
  
  if (last_value < current_value) periods[8] = current_value - last_value;
  else periods[8] = (UINT_MAX - last_value) + current_value;
  last_value = current_value;
}*/

/*---------------------------Public Function Definitions----------------------*/
void IC_Init(const kICModule module,
             const uint8_t RPn,
             const uint16_t timeout) {
  timeouts[module] = timeout;
  RPns[module] = RPn;
  periods[module] = UINT_MAX - 1;  // F4: "stopped" until the first edge (was 0 -> GetRPM divided by 0)
  
  // turn on the timing base if it not on already
  /*if (!is_timer3_running) {
    T3CONbits.TCKPS = 0b11;   // configure prescaler to divide-by-256
    _T3IF = 0;
    //_T3IE = 1;
    T3CONbits.TON = 1;        // turn on the timer
    is_timer3_running = YES;
    
    InitTimer4();
  }*/

  // Switched timer3 to timer2 (timer 2 not used in regular power board firmware)
  //Timer 4 used in regular power board firmware, but only in IC interrupts.
  if (!is_timer3_running) {
    T5CONbits.TCKPS = 0b11;   // configure prescaler to divide-by-256
    _T5IF = 0;
    //_T3IE = 1;
    T5CONbits.TON = 1;        // turn on the timer
    is_timer3_running = YES;
    
    InitTimer4();
  }


  // initialize the given input capture hardware module
  switch (module) {
    case kIC01: InitIC1(RPn); break;
    case kIC02: InitIC2(RPn); break;
    case kIC03: InitIC3(RPn); break;
    case kIC04: InitIC4(RPn); break;
    case kIC05: InitIC5(RPn); break;
    case kIC06: InitIC6(RPn); break;
    case kIC07: InitIC7(RPn); break;
    case kIC08: InitIC8(RPn); break;
    case kIC09: InitIC9(RPn); break;
  }
}


// F1: low 16 bits of the Timer4 tick counter (3.95 kHz). A single 16-bit
// load, so it is atomic; used by the UART RX ISR for the inter-byte timeout.
uint16_t IC_ticks16(void) {
  return (uint16_t)time;
}

unsigned int IC_period(const kICModule module) {
  return periods[module];
}

// 20004: stale timeout as a runtime parameter (main loop only, like
// IC_UpdatePeriods, so the 32-bit store does not race).
void IC_SetTimeout(const kICModule module, const uint16_t timeout) {
  timeouts[module] = timeout;
}

// 20004: Timer4 ticks since the last edge (reset by IC_UpdatePeriods when it
// sees edge_seen[]). Main loop only.
uint32_t IC_since_edge_t4(const kICModule module) {
  return elapsed_times[module];
}

// 20008: copy of the edge ring of a drive tach (kIC01/kIC02) and Timer5 now,
// taken with interrupts held off so the copy and "now" belong together.
// Main loop only. A channel without a ring reports no edges.
void IC_edges(const kICModule module, sc_edges_t *e) {
  if (module > kIC02) { e->n = 0; e->now = TMR5; return; }
  __builtin_disi(0x3FFF);
  sc_ring_copy(&edge_ring[module], e);
  e->now = TMR5;
  DISICNT = 0;                     // interrupts back on
}

// 20009: direction-filter diagnostics (regs 249/251) and the glitch rule switch
uint16_t IC_dir_changes(const kICModule module) { return module <= kIC02 ? ic_dir_changes[module] : 0u; }
uint16_t IC_dir_glitches(const kICModule module) { return module <= kIC02 ? ic_dir_glitches[module] : 0u; }
// 20009: on a change (CL_FLAGS bit 3 written) both sides restart
// their reading: the bit-3 stale test runs only with the tolerance on, so a reading taken
// under it could otherwise linger up to ~0.7 s after 11 -> 3 on a rocking side
void IC_set_dir_glitch_tol(uint8_t on) {
  uint8_t v = on ? 1u : 0u, i;
  if (v == ic_dir_glitch_tol) return;
  IC_IRQ_HOLD();
  ic_dir_glitch_tol = v;
  for (i = 0; i < 2; i++) { periods[i] = UINT_MAX - 1; sc_ring_reset(&edge_ring[i]); }
  IC_IRQ_RELEASE();
}
// 20009: the DIRO level the setpoint asks for (0/1), 0xFF = none; main loop, 8-bit store
void IC_set_sp_diro(const kICModule module, uint8_t diro) { if (module <= kIC02) ic_sp_diro[module] = diro; }
uint32_t IC_edge_age_t4(const kICModule module) { return module <= kIC02 ? ic_edge_age[module] : 0xFFFFFFFFu; }
uint16_t IC_pos(const kICModule module) { return module <= kIC02 ? ic_pos[module] : 0u; }   // 20009

int MotorDirection(int Channel){
  return measuredMotorDirection[Channel];
}

void IC_UpdatePeriods(void) {
  // reset any periods if it has been too long 
  static uint32_t last_time = 0;

  //disable interrupts for 7 cycles since time is not guaranteed to be atomicS
  __builtin_disi(7);
  uint32_t current_time = time;
  uint8_t i;
  int32_t delta_time;
  for (i = 0; i < MAX_NUM_IC_PINS; i++) {
    //handle rollover
    if (last_time > current_time){
      //32-bit 
      delta_time = (0xFFFFFFFF - last_time) + current_time;
    }
    else{
      delta_time = current_time - last_time;
    }
    //delta_time = (current_time - last_time); // not OK ON ROLLOVER!
    if (edge_seen[i]) {            // F4: edge since last pass -> restart the stale timer
      edge_seen[i] = 0;
      elapsed_times[i] = 0;
      if (i < 2) ic_edge_age[i] = 0;                                   // 20009
    } else {
      elapsed_times[i] += delta_time;
      if (i < 2 && ic_edge_age[i] < 0xFFFF0000u) ic_edge_age[i] += delta_time;   // 20009
    }
    if (i < 2) {                   // 20009: time since the last progress edge (bit 3)
      uint32_t lim = timeouts[i] * T4_TICKS_PER_MS;
      // 20009: the test of ic_prog_seen and the stale write run with interrupts
      // held off, so a progress edge the ISR accepts in between is not overwritten as stale
      IC_IRQ_HOLD();
      if (ic_prog_seen[i]) { ic_prog_seen[i] = 0; ic_prog_age[i] = 0; }
      else if (ic_prog_age[i] < 0xFFFF0000u) {
        uint8_t was_fresh = (uint8_t)(ic_prog_age[i] <= lim);
        ic_prog_age[i] += delta_time;
        // once, when it passes the stale timeout: no reading until the next progress
        // edge, which then only restarts the interval (ic_edge_accept)
        if (was_fresh && ic_prog_age[i] > lim && ic_dir_glitch_tol) periods[i] = UINT_MAX - 1;
      }
      IC_IRQ_RELEASE();
    }
    // NB: be consistent in units of timer4 ticks
    if ((timeouts[i] * T4_TICKS_PER_MS) < elapsed_times[i]) {
      //The value chosen (65534) is useful for debugging. Still means 0 speed.
      periods[i] = UINT_MAX - 1; 
      elapsed_times[i] = 0;
      if (i == 0) {
        Nop();
      }
    }
  }
  last_time = current_time;
}


void IC_Deinit(void) {
 /* // TODO: test this
  uint8_t i;
  for (i = 0; i < MAX_NUM_IC_PINS; i++) {
    // un-map mapped pins
    if (RPns[i]) PPS_MapPeripheral(RPns[i], OUTPUT, FN_NULL);
    
    // clear module-level arrays
    timeouts[i] = 0;
    RPns[i] = 0;
    elapsed_times[i] = 0;
    periods[i] = 0;
  }
  
  T3CONbits.TON = 0;  // turn OFF Timer3
  is_timer3_running = NO;*/
}


/*---------------------------Private Function Definitions---------------------*/
static void InitTimer4(void) {
  T4InterruptUserFunction=T4_ISR;
  T4CONbits.TON = 0;        // turn off the timer while we configure it
  T4CONbits.TCS = 0;        // use the internal, system clock
  T4CONbits.T32 = 0;        // make explicit that we are not using 32 bit timer function
  PR4 = 0x0fd0;
  T4CONbits.TCKPS = 0b00;   // configure prescaler to divide-by-1
  _T4IF = 0;                // begin with the interrupt flag cleared
  _T4IE = 1;                // enable the interrupt
  T4CONbits.TON = 1;        // turn on the timer
}

  
static void InitIC1(const uint8_t RPn) {
  // clear the input capture FIFO buffer
  uint16_t temp;
	while (IC1CON1bits.ICBNE) {temp = IC1BUF;};
  
  // configure the input capture
  //IC1CON1bits.ICTSEL = 0;   // use Timer3 as the time base
  IC1CON1bits.ICTSEL = 0b011;   // use Timer5 as the time base
  IC1CON1bits.ICI = 0b00;   // fire the interrupt every capture event
  IC1CON1bits.ICM = 0b001;  // capture event on EVERY edge (not just every rising anymore)
  //IPC0bits.IC1IP2 = 0; //set lower priority
  
  //PPS_MapPeripheral(RPn, INPUT, FN_IC1);
  _IC1R = RPn;

  IC1InterruptUserFunction=IC1_ISR;

  _IC1IF = 0;               // begin with the interrupt flag cleared
  _IC1IE = 1;               // enable this interrupt
}


static void InitIC2(const uint8_t RPn) {
  uint16_t temp;
	while (IC2CON1bits.ICBNE) {temp = IC2BUF;};

//  IC2CON1bits.ICTSEL = 0;
  IC2CON1bits.ICTSEL = 0b011;   // use Timer5 as the time base
  IC2CON1bits.ICI = 0b00;
  IC2CON1bits.ICM = 0b001;      // capture event on EVERY edge (not just every rising anymore)
  //IPC1bits.IC2IP2 = 0; //set lower priority

  IC2InterruptUserFunction=IC2_ISR;
  
  //PPS_MapPeripheral(RPn, INPUT, FN_IC2);
  _IC2R = RPn; 
  _IC2IF = 0;
  _IC2IE = 1;
}


static void InitIC3(const uint8_t RPn) {
/*  uint16_t temp;
	while (IC3CON1bits.ICBNE) {temp = IC3BUF;};

  IC3CON1bits.ICTSEL = 0;
  IC3CON1bits.ICI = 0b00;
  IC3CON1bits.ICM = 0b011;
  
//  PPS_MapPeripheral(RPn, INPUT, FN_IC3);
  _IC3R = RPn;
  
  _IC3IF = 0;
  _IC3IE = 1;*/
}


static void InitIC4(const uint8_t RPn) {
/*  uint16_t temp;
	while (IC4CON1bits.ICBNE) {temp = IC4BUF;};

  IC4CON1bits.ICTSEL = 0;
  IC4CON1bits.ICI = 0b00;
  IC4CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC4);
  
  _IC4IF = 0;
  _IC4IE = 1;*/
}


static void InitIC5(const uint8_t RPn) {
/*  uint16_t temp;
	while (IC5CON1bits.ICBNE) {temp = IC5BUF;};

  IC5CON1bits.ICTSEL = 0;
  IC5CON1bits.ICI = 0b00;
  IC5CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC5);
  
  _IC5IF = 0;
  _IC5IE = 1;*/
}


static void InitIC6(const uint8_t RPn) {
/*  uint16_t temp;
	while (IC6CON1bits.ICBNE) {temp = IC6BUF;};

  IC6CON1bits.ICTSEL = 0;
  IC6CON1bits.ICI = 0b00;
  IC6CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC6);
  
  _IC6IF = 0;
  _IC6IE = 1;*/
}


static void InitIC7(const uint8_t RPn) {
/*  uint16_t temp;
	while (IC7CON1bits.ICBNE) {temp = IC7BUF;};

  IC7CON1bits.ICTSEL = 0;
  IC7CON1bits.ICI = 0b00;
  IC7CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC7);
  
  _IC7IF = 0;
  _IC7IE = 1;*/
}


static void InitIC8(const uint8_t RPn) {
 /* uint16_t temp;
	while (IC8CON1bits.ICBNE) {temp = IC8BUF;};

  IC8CON1bits.ICTSEL = 0;
  IC8CON1bits.ICI = 0b00;
  IC8CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC8);
  
  _IC8IF = 0;
  _IC8IE = 1;*/
}


static void InitIC9(const uint8_t RPn) {
 /* uint16_t temp;
	while (IC9CON1bits.ICBNE) {temp = IC9BUF;};

  IC9CON1bits.ICTSEL = 0;
  IC9CON1bits.ICI = 0b00;
  IC9CON1bits.ICM = 0b011;
  
  PPS_MapPeripheral(RPn, INPUT, FN_IC9);
  
  _IC9IF = 0;
  _IC9IE = 1;*/
}
