// ============================================================================
//  Generic 3-Axis Stepper Controller  (RP2040 + TMC2209 + PIO step generation)
//  with TMC2209 StallGuard4 sensorless homing (BTT SKR Pico)
//  and StallGuard-based stall detection during normal moves.
//
//  Control is via JSON lines over USB serial, one command per line.
//  Axis names X / Y / Z map 1:1 to the 3D printer board's driver slots,
//  so existing wiring is unchanged.
//
//  Position is measured in degrees of the *output* shaft (after gearing),
//  relative to wherever the machine was at power-up (or the last "zero").
//
//  --- Command summary (see help command for the live list) -------------------
//  {"cmd":"ping"}
//  {"cmd":"status"}
//  {"cmd":"pos"}
//  {"cmd":"zero"}                            zero all axes (define origin)
//  {"cmd":"zero","axis":"y"}
//  {"cmd":"enable","axis":"x","on":false}    motor power (omit axis = all)
//  {"cmd":"move","x":90,"y":-15}             RELATIVE move, degrees
//  {"cmd":"moveto","x":0,"z":45}             ABSOLUTE move to position
//  {"cmd":"move","axis":"x","value":1600,"units":"steps"}
//  {"cmd":"moveto","x":2,"units":"rev","speed":120}
//  {"cmd":"run","axis":"x","speed":90}       constant speed, sign = direction
//  {"cmd":"stop"}                            ramped stop, all axes
//  {"cmd":"stop","axis":"x","now":true}      immediate stop
//  {"cmd":"home"}                            moveto 0 on every axis
//  {"cmd":"sensorhome","axis":"x"}           StallGuard homing (alias: shome)
//  {"cmd":"guard","axis":"x","on":true,"sgthrs":8}   stall guard during moves
//  {"cmd":"stealth","axis":"x","on":true}    force chopper mode
//  {"cmd":"sg"}                              one-shot StallGuard readout
//  {"cmd":"sgmon","axis":"x","interval":100} stream SG_RESULT, 0 = off
//  {"cmd":"config","axis":"x","current":900,"maxSpeed":200,"accel":1080}
//  {"cmd":"report","interval":250}           auto position stream, 0 = off
//
//  units: "deg" (default) | "steps" | "rev"
//  speed: same units per second. Omit to use the axis max speed.
//
//  Replies are JSON lines:
//    {"type":"ack"|"error"|"pos"|"status"|"done"|"info"|"homed"|"sg"|"sgmon"|"idle"}
//  A positioning move emits {"type":"done","axis":"x",...} when it lands.
//  A homing run emits {"type":"homed","axis":"x","ok":true|false,...}.
//  An idle timeout emits {"type":"idle","axis":"x",...} and clears "homed".
//  A detected stall or driver fault emits
//    {"type":"error","code":"stall"|"drvFault","axis":"x",...}
//  and the move is aborted, with "homed" cleared. No "done" follows.
//
//  --- WHAT THE MOVE GUARD CAN AND CANNOT DO ----------------------------------
//  There is no encoder on this machine. The guard watches StallGuard4, which
//  detects a STALL - the motor losing sync with the field. It does not measure
//  position, so:
//    - A hard stall (crash, jam, seized bearing) is caught reliably.
//    - Losing two or three steps to a momentary torque dip is NOT caught.
//    - Only the constant-speed cruise phase is monitored. Acceleration and
//      deceleration are blanked because SG_RESULT is velocity-dependent, so a
//      short move that never reaches cruise gets no coverage at all.
//  Treat a clean run as "no stall was detected", not as "position is verified".
//  If the VAD fixture needs verified angular position, that needs an encoder
//  or an index mark, not this.
//
//  StallGuard4 works only in StealthChop, so the guard requires
//  USE_SPREADCYCLE 0. It disables itself and says so if that is not the case.
//
//  Reading SG_RESULT costs a blocking ~1.2 ms UART transaction. That is longer
//  than the PIO FIFO holds at high step rates, so polling too fast would
//  starve the pulse stream and cause the very glitch it is looking for. The
//  guard therefore refuses to run above GUARD_MAX_RATE_HZ, and only polls when
//  the FIFO is full. Raising TMC_UART_BAUD shortens the read and raises the
//  usable ceiling.
// ============================================================================

#include <Arduino.h>
#include <TMCStepper.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <math.h>
#include "board.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"

// ============================================================================
//  >>>>>>>>>>>>>>>>>>>>>>>  EDIT EVERYTHING HERE  <<<<<<<<<<<<<<<<<<<<<<<<<<<
// ============================================================================

#define R_SENSE            TMC_R_SENSE
#define AXIS_COUNT         3

// --- Motor / mechanics ------------------------------------------------------
// STEPS_PER_REV : full steps per motor revolution (1.8 deg = 200, 0.9 deg = 400)
// MICROSTEPS    : TMC2209 microstepping (1,2,4,8,16,32,64,128,256)
// GEAR_RATIO    : motor revolutions per ONE output revolution.
//                 1.0 = motor shaft is the output
//                 5.0 = 5:1 reduction  |  belt: (out_teeth / motor_teeth)
// INVERT_DIR    : 1 flips which way "positive" turns, without rewiring
// CURRENT_MA    : TMC2209 RMS coil current.
//                 A NEMA17-48mm is typically rated 1.5-2.0 A PEAK per phase.
//                 RMS = peak * 0.707, so 1.5 A peak -> ~1060 mA here.
//                 On a bare (uncooled) TMC2209, stay <= ~1000 mA RMS.
// MAX_SPEED     : output degrees/second ceiling
// ACCEL         : output degrees/second^2 ramp rate
// START_SPEED   : output degrees/second the ramp starts from and stops at.
//
// SPEED / RPM REFERENCE at 1:1, 1.8 deg motor (RPM = deg_per_s / 6):
//   deg/s :   30    90   180   200   360   540   720
//   RPM   :    5    15    30    33    60    90   120

#define X_STEPS_PER_REV    200.0f      // NEMA17, 1.8 deg
#define X_MICROSTEPS       16
#define X_GEAR_RATIO       1.0f        // 1:1, no reduction
#define X_INVERT_DIR       0
#define X_CURRENT_MA       900
#define X_MAX_SPEED        200.0f      // 33 RPM = 1778 steps/s
#define X_ACCEL            1080.0f     // reach max in ~0.2 s
#define X_START_SPEED      3.0f

#define Y_STEPS_PER_REV    200.0f
#define Y_MICROSTEPS       16
#define Y_GEAR_RATIO       1.0f
#define Y_INVERT_DIR       0
#define Y_CURRENT_MA       900
#define Y_MAX_SPEED        540.0f      // 90 RPM = 4800 steps/s
#define Y_ACCEL            1080.0f
#define Y_START_SPEED      3.0f

#define Z_STEPS_PER_REV    200.0f
#define Z_MICROSTEPS       32
#define Z_GEAR_RATIO       1.0f
#define Z_INVERT_DIR       0
#define Z_CURRENT_MA       900
#define Z_MAX_SPEED        540.0f      // 90 RPM = 9600 steps/s at 32 usteps
#define Z_ACCEL            1080.0f
#define Z_START_SPEED      3.0f

// SpreadCycle vs StealthChop for NORMAL motion.
// 0 = StealthChop: near silent, loses torque under acceleration, and is what
//     StallGuard4 needs - so the move guard only works with this set to 0.
// 1 = SpreadCycle: audible, honest torque everywhere, move guard unavailable.
// Homing always uses StealthChop regardless; home_restore_driver() puts this
// setting back afterwards.
#define USE_SPREADCYCLE    0

// --- Move guard (stall detection during move / moveto / run) ----------------
// GUARD_SGTHRS   : per-axis threshold, SEPARATE from the homing one and
//                  deliberately LESS sensitive. Homing wants to trip on the
//                  mechanical stop; a move wants to trip only on a real fault.
//                  Trips when SG_RESULT < GUARD_SGTHRS*2 for GUARD_HITS polls.
//                  Start at roughly half the homing SGTHRS and lower it if you
//                  get false trips.
// GUARD_MAX_RATE_HZ : above this step rate the guard stays off, because the
//                  blocking UART read would starve the PIO FIFO. With the FIFO
//                  join enabled the buffer is 8 words; at 3000 steps/s that is
//                  2.7 ms against a ~1.2 ms read, which is comfortable.
#define X_GUARD_SGTHRS     7
#define Y_GUARD_SGTHRS     7
#define Z_GUARD_SGTHRS     7

#define GUARD_ENABLED_DEFAULT  1
#define GUARD_POLL_MS      8       // between SG_RESULT reads while cruising
#define GUARD_HITS         4       // consecutive low readings before faulting
#define GUARD_BLANK_MS     150     // time at cruise before arming
#define GUARD_MAX_RATE_HZ  3000.0f // step/s ceiling for guarding, 0 = no limit
#define GUARD_CHECK_DRV    1       // also poll DRV_STATUS for hard faults
#define GUARD_DRV_MS       500     // DRV_STATUS poll period during a move

// DRV_STATUS bits treated as hard faults: OT, S2GA, S2GB, S2VSA, S2VSB.
// OTPW (bit 0) is a warning only and is reported, not faulted on.
#define DRV_FAULT_MASK     0x000000CEUL
#define DRV_OTPW_BIT       0x00000001UL

// --- Idle parking -----------------------------------------------------------
// After this long with no motion, the driver is powered down and "homed" is
// cleared, because an unpowered rotor can be turned by hand or by the load.
#define IDLE_TIMEOUT_MS    300000UL   // 5 min, 0 = never park
// 1 = firmware refuses positioning moves on an unhomed axis.
// 0 = firmware allows them; the host decides when to re-home using the
//     "idle" event and the "homed" flag in status. "run" is never blocked
//     either way, so you can always jog to recover.
#define REQUIRE_HOMED      0

// --- Sensorless homing ------------------------------------------------------
// HOME_DIR       : +1 / -1, which way to seek the stop
// HOME_SPEED     : output deg/s during the seek. The most sensitive parameter
//                  after SGTHRS - SG_RESULT is strongly velocity-dependent,
//                  so changing this invalidates your threshold.
// HOME_SGTHRS    : 0..255. HIGHER = MORE SENSITIVE (trips earlier).
//                  Stall trips when SG_RESULT < SGTHRS*2.
// HOME_CURRENT_MA: RMS current during the seek. Lower current stalls sooner
//                  and hits the mechanical stop softer.
// HOME_BACKOFF   : deg to retract off the stop after the stall
// HOME_MAX_TRAVEL: deg of travel before giving up (safety)
// HOME_OFFSET    : position in deg assigned to the stall point
// DIAG_INVERT    : only used when HOME_USE_DIAG is 1

#define X_HOME_DIR         -1
#define X_HOME_SPEED       30.0f       // 5 RPM
#define X_HOME_SGTHRS      14          // trips at SG_RESULT < 28
#define X_HOME_CURRENT_MA  700
#define X_HOME_BACKOFF     5.0f
#define X_HOME_MAX_TRAVEL  400.0f
#define X_HOME_OFFSET      0.0f
#define X_DIAG_INVERT      0

#define Y_HOME_DIR         -1
#define Y_HOME_SPEED       30.0f
#define Y_HOME_SGTHRS      14
#define Y_HOME_CURRENT_MA  700
#define Y_HOME_BACKOFF     5.0f
#define Y_HOME_MAX_TRAVEL  400.0f
#define Y_HOME_OFFSET      0.0f
#define Y_DIAG_INVERT      0

#define Z_HOME_DIR         -1
#define Z_HOME_SPEED       30.0f
#define Z_HOME_SGTHRS      14
#define Z_HOME_CURRENT_MA  700
#define Z_HOME_BACKOFF     5.0f
#define Z_HOME_MAX_TRAVEL  400.0f
#define Z_HOME_OFFSET      0.0f
#define Z_DIAG_INVERT      0

// 0 = poll SG_RESULT over UART in software (default, far easier to debug)
// 1 = use the DIAG pin on the endstop header (needs the driver jumper fitted)
#define HOME_USE_DIAG      0
#define HOME_SG_POLL_MS    4       // UART read is ~1 ms; 4 ms is under one step
#define HOME_SG_HITS       3       // consecutive low readings before believing it

// Emit an advisory when a homing run is requested below this motor RPM.
// Set to 0 to silence it - this machine deliberately homes at ~5 RPM.
#define HOME_RPM_WARN      0.0f

// StealthChop PWM autoscale needs standstill time to calibrate (AT#1).
#define HOME_SETTLE_MS     250
// How long to stay at constant seek speed before believing any stall signal.
#define HOME_BLANK_MS      120
// Absolute ceiling on one homing attempt.
#define HOME_TIMEOUT_MS    30000
#define TMC_FCLK_HZ        12000000.0f   // TMC2209 internal oscillator

// --- Global behaviour -------------------------------------------------------
#define MAX_STEP_RATE_HZ   60000.0f    // hard ceiling on pulse rate per axis
#define HOLD_ENABLED       true        // true = keep coils energised when idle
#define REPORT_INTERVAL_MS 0           // startup auto-report period, 0 = off
#define SERIAL_BAUD        115200
#define TMC_UART_TX        8           // MySerial1 pins (unchanged)
#define TMC_UART_RX        9
// TMC2209 auto-detects baud from the sync byte. 115200 is the safe default;
// 250000 halves every register read and roughly doubles the rate at which the
// move guard can poll. Raise only after confirming tmcOk still reads true.
#define TMC_UART_BAUD      115200
#define STEPPER_ENABLE_ACTIVE_LOW  1   // typical for TMC2209 EN pin

// The PIO program never uses the RX FIFO, so joining it into TX doubles the
// step buffer from 4 to 8 words. This is what makes it safe to do a blocking
// UART read mid-move. Set to 0 to go back to the stock 4-deep behaviour.
#define USE_TX_FIFO_JOIN   1

// ============================================================================
//  Derived constants - no need to edit below unless changing behaviour
// ============================================================================

#define PIO_CLK_HZ         1000000.0f  // PIO state machine tick = 1 us
#define PIO_LOOP_OVERHEAD  5           // instruction cycles per generated step

#if USE_TX_FIFO_JOIN
  #define PIO_FIFO_DEPTH   8
#else
  #define PIO_FIFO_DEPTH   4
#endif

UART MySerial1(TMC_UART_TX, TMC_UART_RX, NC, NC);

TMC2209Stepper tmc_x(&MySerial1, R_SENSE, TMC_ADDR_STEPPER_X);
TMC2209Stepper tmc_y(&MySerial1, R_SENSE, TMC_ADDR_STEPPER_Y);
TMC2209Stepper tmc_z(&MySerial1, R_SENSE, TMC_ADDR_STEPPER_Z);
TMC2209Stepper* tmc[AXIS_COUNT] = { &tmc_x, &tmc_y, &tmc_z };

// ============================================================================
//  PIO step pulse generator
//
//  One 32-bit word pushed into the TX FIFO produces exactly ONE step pulse,
//  followed by a delay of (word + 5) microseconds. That 1:1 relationship is
//  what makes step counting exact: we count what we push.
// ============================================================================

static const uint16_t stepper_program_instructions[] = {
  0x80a0,   // pull block       ; wait for a delay word
  0x6040,   // out y, 32        ; move it into Y as a countdown
  0xe001,   // set pins, 1      ; STEP high  (1 us)
  0xe000,   // set pins, 0      ; STEP low   (1 us)
  0x0084,   // jmp y--, 4       ; spin here Y+1 times, then wrap to 0
};

static const struct pio_program stepper_program = {
  .instructions = stepper_program_instructions,
  .length       = 5,
  .origin       = -1,
};

// ============================================================================
//  Axis state
// ============================================================================

enum AxisState : uint8_t { ST_IDLE = 0, ST_RUNNING, ST_DRAINING };

// Homing phases:
//   SETTLE      standstill so StealthChop calibrates its PWM regulator
//   PREBACKOFF  we were already sitting on the stop, peel off first
//   SEEK        constant-speed run toward the stop, detection armed after blanking
//   BACKOFF     retract off the stop after the stall
enum HomePhase : uint8_t {
  HOME_NONE = 0, HOME_SETTLE, HOME_PREBACKOFF, HOME_SEEK, HOME_BACKOFF
};

struct Axis {
  const char* name;

  // hardware
  uint      step_pin, dir_pin, en_pin;
  PIO       pio;
  uint      sm;
  uint      offset;

  // configuration (all internal units are STEPS)
  float     steps_per_deg;
  float     max_speed;        // steps/s
  float     accel;            // steps/s^2
  float     start_speed;      // steps/s
  bool      invert_dir;
  uint16_t  current_ma;
  uint16_t  microsteps;

  // runtime
  AxisState state;
  bool      continuous;       // true = free run, false = go N steps
  bool      stopping;         // ramping down to a halt
  bool      enabled;          // driver powered
  int       dir;              // +1 / -1 (logical, before inversion)
  long      target;           // steps to queue for this move
  long      queued;           // steps queued so far
  long      position;         // signed steps from origin
  float     speed;            // current steps/s
  float     speed_cmd;        // requested steps/s
  uint32_t  last_period_us;
  uint32_t  drain_deadline;

  uint8_t   tmc_status;       // 0 = UART link OK, else driver never answered

  // sensorless homing
  uint8_t   idx;              // index into tmc[]
  uint      diag_pin;
  bool      diag_invert;
  int8_t    home_dir;
  float     home_speed;       // steps/s
  uint8_t   home_sgthrs;
  uint16_t  home_current_ma;
  float     home_backoff;     // steps
  long      home_max_steps;
  long      home_offset;      // steps
  bool      homed;

  HomePhase home_phase;
  uint32_t  home_phase_t;
  uint32_t  home_start_t;
  uint32_t  home_at_speed_t;
  bool      home_armed;
  long      home_start_pos;

  // StallGuard software polling / diagnostics
  uint32_t  sg_poll_t;
  uint16_t  sg_last;
  uint16_t  sg_min;
  uint16_t  sg_max;
  uint8_t   sg_hits;

  // move guard
  bool      guard_enabled;
  uint8_t   guard_sgthrs;
  bool      guard_armed;
  uint32_t  guard_at_speed_t;
  uint32_t  guard_poll_t;
  uint32_t  guard_drv_t;
  uint8_t   guard_hits;
  uint16_t  guard_sg_min;
  uint32_t  guard_faults;     // cumulative count since boot

  // idle parking
  uint32_t  last_active;
  bool      idle_parked;
};

Axis axis[AXIS_COUNT];

uint32_t report_interval = REPORT_INTERVAL_MS;
uint32_t last_report = 0;

// live StallGuard monitor
int      sgmon_axis     = -1;
uint32_t sgmon_interval = 0;
uint32_t sgmon_last     = 0;

char     line_buf[256];
uint16_t line_len = 0;

// ============================================================================
//  Small helpers
// ============================================================================

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Classic constant-acceleration update, done per step instead of per timer
// tick: v_new = sqrt(v^2 +/- 2*a). No elapsed-time measurement needed.
static inline float ramp(float v, float a, bool up, float vmin, float vmax) {
  float v2 = v * v + (up ? 2.0f * a : -2.0f * a);
  if (v2 < vmin * vmin) v2 = vmin * vmin;
  float nv = sqrtf(v2);
  return nv > vmax ? vmax : nv;
}

static inline uint32_t speed_to_delay(float steps_per_sec) {
  float period_us = 1000000.0f / steps_per_sec;
  float d = period_us - (float)PIO_LOOP_OVERHEAD;
  if (d < 1.0f) d = 1.0f;
  return (uint32_t)d;
}

static inline void driver_power(Axis* a, bool on) {
  a->enabled = on;
#if STEPPER_ENABLE_ACTIVE_LOW
  digitalWrite(a->en_pin, on ? LOW : HIGH);
#else
  digitalWrite(a->en_pin, on ? HIGH : LOW);
#endif
}

// Anything that puts the motor back under power counts as activity and
// cancels the parked state. Called from every path that energises a driver.
static inline void mark_active(Axis* a) {
  a->last_active = millis();
  a->idle_parked = false;
}

// TSTEP is the time between 1/256 microsteps in units of 1/fCLK. StallGuard is
// gated off below the velocity that corresponds to TCOOLTHRS.
static uint32_t tcoolthrs_for(Axis* a, float steps_per_sec) {
  float usteps256 = steps_per_sec * (256.0f / (float)a->microsteps);
  if (usteps256 < 1.0f) return 0xFFFFF;
  float t = TMC_FCLK_HZ / usteps256;
  if (t > 1048575.0f) t = 1048575.0f;
  if (t < 1.0f)       t = 1.0f;
  return (uint32_t)t;
}

static inline bool diag_triggered(Axis* a) {
  bool raw = (digitalRead(a->diag_pin) == HIGH);
  return a->diag_invert ? !raw : raw;
}

// Motor shaft RPM, for sanity-checking homing speed.
static inline float motor_rpm(Axis* a, float steps_per_sec) {
  float full_steps = steps_per_sec / (float)a->microsteps;
  return full_steps * 60.0f / 200.0f;   // assumes 200 full steps/rev
}

// StallGuard only updates above the velocity implied by TCOOLTHRS. The guard
// needs it active across the whole normal speed range, so set the gate just
// above standstill when guarding, and off entirely when not.
static void apply_guard_tcoolthrs(Axis* a) {
  if (a->guard_enabled && !USE_SPREADCYCLE)
    tmc[a->idx]->TCOOLTHRS(tcoolthrs_for(a, a->start_speed));
  else
    tmc[a->idx]->TCOOLTHRS(0);
}

// ============================================================================
//  PIO control
// ============================================================================

void pio_axis_init(Axis* a, PIO pio, uint sm, uint offset,
                   uint step_pin, uint dir_pin, uint en_pin) {
  a->pio = pio; a->sm = sm; a->offset = offset;
  a->step_pin = step_pin; a->dir_pin = dir_pin; a->en_pin = en_pin;

  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_set_pins(&c, step_pin, 1);
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / PIO_CLK_HZ);
  sm_config_set_wrap(&c, offset, offset + stepper_program.length - 1);
#if USE_TX_FIFO_JOIN
  // The program only ever pulls; the RX FIFO is dead weight. Joining gives an
  // 8-word step buffer, which is what lets a blocking UART read happen mid-move
  // without starving the pulse stream.
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
#endif

  pio_gpio_init(pio, step_pin);
  pio_sm_set_consecutive_pindirs(pio, sm, step_pin, 1, true);

  pinMode(dir_pin, OUTPUT);
  digitalWrite(dir_pin, LOW);
  pinMode(en_pin, OUTPUT);

  pio_sm_init(pio, sm, offset, &c);
}

// Deliberately identical to the sequence in the original firmware:
// clear the FIFO, then enable. Nothing else.
//
// Do NOT add pio_sm_restart() / pio_sm_clkdiv_restart() / pio_sm_exec() here.
// Writing SMx_INSTR while the state machine is disabled has latching behaviour
// that is easy to get wrong, and the program is a self-correcting loop anyway:
// wherever the PC was left, it falls through to "pull block" and waits.
void pio_axis_start(Axis* a) {
  pio_sm_clear_fifos(a->pio, a->sm);
  pio_sm_set_enabled(a->pio, a->sm, true);
}

// Immediate halt. Any words still sitting in the FIFO were counted as
// position when we pushed them but will never be executed, so give them back.
void pio_axis_halt(Axis* a) {
  if (a->state != ST_IDLE) {
    uint pending = pio_sm_get_tx_fifo_level(a->pio, a->sm);
    a->position -= (long)pending * a->dir;
    a->queued   -= (long)pending;
  }
  pio_sm_set_enabled(a->pio, a->sm, false);
  pio_sm_clear_fifos(a->pio, a->sm);

  a->state      = ST_IDLE;
  a->continuous = false;
  a->stopping   = false;
  a->target     = 0;
  a->queued     = 0;
  a->speed      = 0;
  a->speed_cmd  = 0;

  a->guard_armed      = false;
  a->guard_at_speed_t = 0;
  a->guard_hits       = 0;

  if (!HOLD_ENABLED) driver_power(a, false);
}

void set_direction(Axis* a, int dir) {
  a->dir = dir;
  int physical = a->invert_dir ? -dir : dir;
  digitalWrite(a->dir_pin, physical > 0 ? HIGH : LOW);
  delayMicroseconds(10);   // DIR setup time before the first STEP edge
}

// ============================================================================
//  JSON output
// ============================================================================

void send_doc(JsonDocument& doc) {
  doc["ts"] = millis();
  serializeJson(doc, Serial);
  Serial.println();
}

void send_ack(const char* cmd) {
  JsonDocument doc;
  doc["type"] = "ack";
  doc["cmd"]  = cmd;
  send_doc(doc);
}

void send_error(const char* msg) {
  JsonDocument doc;
  doc["type"]    = "error";
  doc["message"] = msg;
  send_doc(doc);
}

void send_info(const char* msg) {
  JsonDocument doc;
  doc["type"]    = "info";
  doc["message"] = msg;
  send_doc(doc);
}

bool any_moving() {
  for (int i = 0; i < AXIS_COUNT; i++)
    if (axis[i].state != ST_IDLE) return true;
  return false;
}

void send_pos() {
  JsonDocument doc;
  doc["type"] = "pos";
  for (int i = 0; i < AXIS_COUNT; i++)
    doc[axis[i].name] = axis[i].position / axis[i].steps_per_deg;
  doc["moving"] = any_moving();
  send_doc(doc);
}

void send_done(Axis* a) {
  JsonDocument doc;
  doc["type"] = "done";
  doc["axis"] = a->name;
  doc["deg"]  = a->position / a->steps_per_deg;
  doc["steps"] = a->position;
  send_doc(doc);
}

// Always reports what StallGuard actually saw during the seek, so a failure
// tells you whether the signal was flat, noisy, or simply never low enough.
// Worth logging sgMin across a warm-up cycle: if it drifts near sgTrip while
// free-running, you will start getting phantom stalls mid-seek.
void send_homed(Axis* a, bool ok, const char* why) {
  JsonDocument doc;
  doc["type"]    = "homed";
  doc["axis"]    = a->name;
  doc["ok"]      = ok;
  doc["deg"]     = a->position / a->steps_per_deg;
  doc["steps"]   = a->position;
  doc["sgMin"]   = a->sg_min;
  doc["sgMax"]   = a->sg_max;
  doc["sgTrip"]  = (uint16_t)a->home_sgthrs * 2;
  doc["homeRpm"] = motor_rpm(a, a->home_speed);
  if (why) doc["reason"] = why;
  send_doc(doc);
}

void send_status() {
  JsonDocument doc;
  doc["type"] = "status";
  JsonArray arr = doc["axes"].to<JsonArray>();
  for (int i = 0; i < AXIS_COUNT; i++) {
    Axis* a = &axis[i];
    JsonObject o = arr.add<JsonObject>();
    o["name"]         = a->name;
    o["deg"]          = a->position / a->steps_per_deg;
    o["steps"]        = a->position;
    o["moving"]       = (a->state != ST_IDLE);
    o["mode"]         = a->continuous ? "run" : "position";
    o["speedDegS"]    = (a->state == ST_IDLE) ? 0.0f
                        : (a->dir * a->speed / a->steps_per_deg);
    o["enabled"]      = a->enabled;
    o["stepsPerDeg"]  = a->steps_per_deg;
    o["maxSpeedDegS"] = a->max_speed / a->steps_per_deg;
    o["accelDegS2"]   = a->accel / a->steps_per_deg;
    o["currentMa"]    = a->current_ma;
    o["microsteps"]   = a->microsteps;
    o["invert"]       = a->invert_dir;
    o["tmcOk"]        = (a->tmc_status == 0);
    o["toff"]         = tmc[i]->toff();          // 0 here = output stage off
    o["drvStatus"]    = tmc[i]->DRV_STATUS();    // bit 31 = standstill
    o["gconf"]        = tmc[i]->GCONF();         // bit 2 = en_spreadcycle

    // homing
    o["homed"]         = a->homed;
    o["homing"]        = (a->home_phase != HOME_NONE);
    o["homePhase"]     = (uint8_t)a->home_phase;
    o["homeDir"]       = a->home_dir;
    o["homeSpeedDegS"] = a->home_speed / a->steps_per_deg;
    o["homeRpm"]       = motor_rpm(a, a->home_speed);
    o["sgthrs"]        = a->home_sgthrs;
    o["sgTrip"]        = (uint16_t)a->home_sgthrs * 2;
    o["sgResult"]      = tmc[i]->SG_RESULT();
    o["useDiag"]       = (bool)HOME_USE_DIAG;
    o["diag"]          = diag_triggered(a);

    // move guard
    o["guard"]         = a->guard_enabled;
    o["guardArmed"]    = a->guard_armed;
    o["guardSgthrs"]   = a->guard_sgthrs;
    o["guardTrip"]     = (uint16_t)a->guard_sgthrs * 2;
    o["guardSgMin"]    = a->guard_sg_min;
    o["guardFaults"]   = a->guard_faults;
    o["guardMaxDegS"]  = GUARD_MAX_RATE_HZ / a->steps_per_deg;

    // idle parking
    o["idleParked"]    = a->idle_parked;
    o["idleSec"]       = (a->state == ST_IDLE && a->home_phase == HOME_NONE)
                         ? (millis() - a->last_active) / 1000.0f : 0.0f;
  }
  doc["reportMs"] = report_interval;
  send_doc(doc);
}

// ============================================================================
//  Motion engine - called continuously from loop()
//
//  Keeps each axis' FIFO topped up. Every word pushed carries the delay for
//  the speed at that instant, so the acceleration profile is baked into the
//  pulse stream itself.
// ============================================================================

void axis_service(Axis* a) {
  if (a->state == ST_RUNNING) {
    while (!pio_sm_is_tx_fifo_full(a->pio, a->sm)) {

      if (!a->continuous) {
        long remaining = a->target - a->queued;
        if (remaining <= 0) { a->state = ST_DRAINING; a->drain_deadline = 0; break; }

        // Distance needed to bleed off current speed down to start_speed.
        float decel_dist = (a->speed * a->speed - a->start_speed * a->start_speed)
                           / (2.0f * a->accel);

        if ((float)remaining <= decel_dist)
          a->speed = ramp(a->speed, a->accel, false, a->start_speed, a->max_speed);
        else if (a->speed < a->speed_cmd)
          a->speed = ramp(a->speed, a->accel, true, a->start_speed, a->speed_cmd);
        else if (a->speed > a->speed_cmd)
          a->speed = ramp(a->speed, a->accel, false, a->speed_cmd, a->max_speed);

      } else {
        if (a->stopping) {
          if (a->speed <= a->start_speed * 1.001f) {
            a->state = ST_DRAINING; a->drain_deadline = 0; break;
          }
          a->speed = ramp(a->speed, a->accel, false, a->start_speed, a->max_speed);
        } else if (a->speed < a->speed_cmd) {
          a->speed = ramp(a->speed, a->accel, true, a->start_speed, a->speed_cmd);
        } else if (a->speed > a->speed_cmd) {
          a->speed = ramp(a->speed, a->accel, false, a->speed_cmd, a->max_speed);
        }
      }

      uint32_t d = speed_to_delay(a->speed);
      a->last_period_us = d + PIO_LOOP_OVERHEAD;
      pio_sm_put(a->pio, a->sm, d);
      a->queued++;
      a->position += a->dir;      // exact: one word == one step
    }
  }

  if (a->state == ST_DRAINING) {
    // All words queued. Wait for the FIFO to empty plus one pulse period so
    // the final step physically completes before we cut the state machine.
    if (!pio_sm_is_tx_fifo_empty(a->pio, a->sm)) {
      a->drain_deadline = 0;
      return;
    }
    uint32_t now = micros();
    if (a->drain_deadline == 0) {
      a->drain_deadline = now + a->last_period_us + 200;
      return;
    }
    if ((int32_t)(now - a->drain_deadline) < 0) return;

    bool was_positioning = !a->continuous;
    pio_axis_halt(a);
    // Suppress "done" for the internal moves the homing sequence makes -
    // homing reports its own completion with "homed".
    if (was_positioning && a->home_phase == HOME_NONE) send_done(a);
  }
}

// ============================================================================
//  Move initiation
// ============================================================================

static inline void guard_reset(Axis* a) {
  a->guard_armed      = false;
  a->guard_at_speed_t = 0;
  a->guard_hits       = 0;
  a->guard_sg_min     = 1023;
  a->guard_poll_t     = millis();
  a->guard_drv_t      = millis();
}

bool axis_move_steps(Axis* a, long rel_steps, float speed_sps) {
  if (rel_steps == 0) return true;

  pio_axis_halt(a);
  driver_power(a, true);
  mark_active(a);

  set_direction(a, rel_steps > 0 ? 1 : -1);
  a->continuous = false;
  a->stopping   = false;
  a->target     = labs(rel_steps);
  a->queued     = 0;
  a->speed_cmd  = clampf(speed_sps, a->start_speed, a->max_speed);
  a->speed      = fminf(a->start_speed, a->speed_cmd);
  guard_reset(a);

  pio_axis_start(a);
  a->state = ST_RUNNING;
  return true;
}

bool axis_run(Axis* a, float signed_speed_sps) {
  if (fabsf(signed_speed_sps) < 0.001f) return true;

  pio_axis_halt(a);
  driver_power(a, true);
  mark_active(a);

  set_direction(a, signed_speed_sps > 0 ? 1 : -1);
  a->continuous = true;
  a->stopping   = false;
  a->target     = 0;
  a->queued     = 0;
  a->speed_cmd  = clampf(fabsf(signed_speed_sps), a->start_speed, a->max_speed);
  a->speed      = fminf(a->start_speed, a->speed_cmd);
  guard_reset(a);

  pio_axis_start(a);
  a->state = ST_RUNNING;
  return true;
}

void axis_stop(Axis* a, bool immediate) {
  if (a->state == ST_IDLE) return;
  if (immediate) {
    pio_axis_halt(a);
    return;
  }
  // Ramped stop: for a positioning move, shorten the target to exactly the
  // distance needed to decelerate from here.
  if (a->continuous) {
    a->stopping = true;
  } else {
    long decel_steps = (long)((a->speed * a->speed - a->start_speed * a->start_speed)
                              / (2.0f * a->accel)) + 1;
    long shortened = a->queued + decel_steps;
    if (shortened < a->target) a->target = shortened;
  }
}

// ============================================================================
//  Move guard - stall and driver-fault detection during motion
//
//  Only runs during the constant-speed cruise portion of a move, because
//  SG_RESULT is velocity-dependent and would trip spuriously on the ramps.
//  Deceleration at the end of a positioning move naturally disarms it.
//
//  On a fault the move is aborted immediately, "homed" is cleared (position
//  is no longer trustworthy) and an error is emitted. No "done" follows.
// ============================================================================

void send_motion_fault(Axis* a, const char* code, const char* msg,
                       long remaining, uint16_t sg, uint32_t drv) {
  JsonDocument d;
  d["type"]      = "error";
  d["code"]      = code;
  d["axis"]      = a->name;
  d["message"]   = msg;
  d["deg"]       = a->position / a->steps_per_deg;
  d["steps"]     = a->position;
  d["remaining"] = remaining;                 // steps not executed
  d["degS"]      = a->speed / a->steps_per_deg;
  d["rpm"]       = motor_rpm(a, a->speed);
  d["sg"]        = sg;
  d["sgTrip"]    = (uint16_t)a->guard_sgthrs * 2;
  d["drvStatus"] = drv;
  d["faults"]    = a->guard_faults;
  send_doc(d);
}

void motion_fault(Axis* a, const char* code, const char* msg,
                  uint16_t sg, uint32_t drv) {
  long remaining = a->continuous ? 0 : (a->target - a->queued);
  a->guard_faults++;
  pio_axis_halt(a);         // also clears guard arming
  a->homed = false;         // step count no longer reflects reality
  send_motion_fault(a, code, msg, remaining, sg, drv);
}

void guard_service(Axis* a) {
  if (!a->guard_enabled) return;
  if (a->home_phase != HOME_NONE) return;   // homing runs its own detection
  if (a->state != ST_RUNNING) {
    a->guard_armed      = false;
    a->guard_at_speed_t = 0;
    a->guard_hits       = 0;
    return;
  }

  // Above this rate a blocking UART read would drain the FIFO faster than we
  // can refill it, so leave the pulse stream alone.
  if (GUARD_MAX_RATE_HZ > 0.0f && a->speed_cmd > GUARD_MAX_RATE_HZ) return;

  // Only meaningful at cruise. Ramps disarm it.
  if (a->speed < a->speed_cmd * 0.98f) {
    a->guard_armed      = false;
    a->guard_at_speed_t = 0;
    a->guard_hits       = 0;
    return;
  }

  if (!a->guard_armed) {
    if (a->guard_at_speed_t == 0) {
      a->guard_at_speed_t = millis();
    } else if (millis() - a->guard_at_speed_t >= GUARD_BLANK_MS) {
      a->guard_armed  = true;
      a->guard_hits   = 0;
      a->guard_sg_min = 1023;
      a->guard_poll_t = millis();
    }
    return;
  }

  // Only read when the buffer is at maximum, so the ~1.2 ms transaction has
  // the most possible slack behind it.
  if (!pio_sm_is_tx_fifo_full(a->pio, a->sm)) return;

  if (millis() - a->guard_poll_t >= GUARD_POLL_MS) {
    a->guard_poll_t = millis();

    uint16_t sg = tmc[a->idx]->SG_RESULT();
    a->sg_last = sg;
    if (sg < a->guard_sg_min) a->guard_sg_min = sg;

    if (sg < (uint16_t)a->guard_sgthrs * 2) {
      if (++a->guard_hits >= GUARD_HITS) {
        motion_fault(a, "stall", "stall detected during move - steps lost",
                     sg, tmc[a->idx]->DRV_STATUS());
        return;
      }
    } else {
      a->guard_hits = 0;
    }
  }

#if GUARD_CHECK_DRV
  // Hard driver faults are unambiguous and worth catching regardless of what
  // StallGuard thinks. Polled slowly because they are not time-critical.
  if (millis() - a->guard_drv_t >= GUARD_DRV_MS) {
    a->guard_drv_t = millis();
    uint32_t drv = tmc[a->idx]->DRV_STATUS();
    if (drv & DRV_FAULT_MASK) {
      motion_fault(a, "drvFault", "TMC2209 driver fault during move",
                   a->sg_last, drv);
      return;
    }
    if (drv & DRV_OTPW_BIT) {
      JsonDocument d;
      d["type"]      = "info";
      d["code"]      = "otpw";
      d["axis"]      = a->name;
      d["message"]   = "driver overtemperature prewarning";
      d["drvStatus"] = drv;
      send_doc(d);
    }
  }
#endif
}

// ============================================================================
//  Idle parking
// ============================================================================

void idle_service(Axis* a) {
  if (IDLE_TIMEOUT_MS == 0) return;

  // Anything in progress counts as activity, including a homing run that is
  // sitting still during its settle phase.
  if (a->state != ST_IDLE || a->home_phase != HOME_NONE) {
    a->last_active = millis();
    return;
  }
  if (a->idle_parked) return;
  if (millis() - a->last_active < IDLE_TIMEOUT_MS) return;

  driver_power(a, false);
  a->idle_parked = true;
  a->homed       = false;   // rotor can be moved by hand now

  JsonDocument d;
  d["type"]    = "idle";
  d["axis"]    = a->name;
  d["message"] = "motor parked, position no longer trusted";
  d["deg"]     = a->position / a->steps_per_deg;
  send_doc(d);
}

// ============================================================================
//  Sensorless homing (StallGuard4)
//
//  Sequence: settle at standstill (StealthChop PWM calibration) -> optional
//  pre-backoff if we are already resting on the stop -> constant-speed seek
//  with detection armed only after a blanking window -> halt on stall, adopt
//  the offset as position -> back off.
//
//  Detection is either the DIAG pin (HOME_USE_DIAG 1) or a software poll of
//  SG_RESULT over UART (default). The software path requires N consecutive
//  low readings, which filters the single-sample noise that makes DIAG
//  twitchy at marginal speeds.
// ============================================================================

// Put the driver back the way normal motion expects it.
void home_restore_driver(Axis* a) {
  TMC2209Stepper* t = tmc[a->idx];
  t->rms_current(a->current_ma);
  t->en_spreadCycle(USE_SPREADCYCLE ? true : false);
  apply_guard_tcoolthrs(a);   // leaves SG active if the move guard wants it
}

void home_abort(Axis* a, const char* why) {
  if (a->home_phase == HOME_NONE) return;
  pio_axis_halt(a);
  home_restore_driver(a);
  a->home_phase = HOME_NONE;
  a->home_armed = false;
  send_homed(a, false, why);
}

void home_start_seek(Axis* a) {
  a->home_start_pos  = a->position;
  a->home_armed      = false;
  a->home_at_speed_t = 0;
  a->sg_hits         = 0;
  a->sg_min          = 1023;
  a->sg_max          = 0;
  a->sg_poll_t       = millis();
  a->home_phase      = HOME_SEEK;
  a->home_phase_t    = millis();
  axis_run(a, a->home_speed * (float)a->home_dir);
  a->home_phase      = HOME_SEEK;   // axis_run does not touch this, kept explicit
}

bool home_begin(Axis* a) {
  if (a->tmc_status != 0) { send_error("cannot home: TMC UART down"); return false; }

  pio_axis_halt(a);
  a->homed  = false;
  a->sg_min = 1023;
  a->sg_max = 0;

  TMC2209Stepper* t = tmc[a->idx];
  t->en_spreadCycle(false);                         // StallGuard4 needs StealthChop
  t->TPWMTHRS(0);                                   // never hand back to SpreadCycle
  t->semin(0);                                      // CoolStep off - it moves the SG baseline
  t->pwm_autoscale(true);
  t->pwm_autograd(true);
  t->rms_current(a->home_current_ma);
  t->SGTHRS(a->home_sgthrs);
  t->TCOOLTHRS(tcoolthrs_for(a, a->home_speed * 0.5f));

  driver_power(a, true);
  mark_active(a);

  a->home_phase   = HOME_SETTLE;
  a->home_phase_t = millis();
  a->home_start_t = millis();
  a->home_armed   = false;

  if (HOME_RPM_WARN > 0.0f) {
    float rpm = motor_rpm(a, a->home_speed);
    if (rpm < HOME_RPM_WARN) {
      JsonDocument d;
      d["type"]    = "info";
      d["message"] = "homing speed below configured StallGuard advisory";
      d["axis"]    = a->name;
      d["rpm"]     = rpm;
      send_doc(d);
    }
  }
  return true;
}

// Returns true when a stall is confirmed. Updates the sg_* diagnostics either
// way, so "homed" can report what the run actually saw.
static bool home_stall_detected(Axis* a) {
#if HOME_USE_DIAG
  return diag_triggered(a);
#else
  if (millis() - a->sg_poll_t < HOME_SG_POLL_MS) return false;
  a->sg_poll_t = millis();

  uint16_t sg = tmc[a->idx]->SG_RESULT();
  a->sg_last = sg;
  if (sg < a->sg_min) a->sg_min = sg;
  if (sg > a->sg_max) a->sg_max = sg;

  if (sg < (uint16_t)a->home_sgthrs * 2) {
    if (++a->sg_hits >= HOME_SG_HITS) return true;
  } else {
    a->sg_hits = 0;
  }
  return false;
#endif
}

void home_service(Axis* a) {
  if (a->home_phase == HOME_NONE) return;

  if (millis() - a->home_start_t > HOME_TIMEOUT_MS) { home_abort(a, "timeout"); return; }

  switch (a->home_phase) {

    case HOME_SETTLE:
      // Standstill time so the StealthChop PWM regulator calibrates.
      if (millis() - a->home_phase_t < HOME_SETTLE_MS) return;
#if HOME_USE_DIAG
      // Already sitting on the stop? Peel off it first.
      if (diag_triggered(a) && a->home_backoff > 0) {
        axis_move_steps(a, (long)(a->home_backoff * -a->home_dir), a->home_speed * 0.5f);
        a->home_phase = HOME_PREBACKOFF;
        return;
      }
#endif
      home_start_seek(a);
      return;

    case HOME_PREBACKOFF:
      if (a->state != ST_IDLE) return;
      home_start_seek(a);
      return;

    case HOME_SEEK: {
      if (!a->home_armed) {
        // Arm only once we've been at constant speed for a while. SG_RESULT is
        // meaningless during acceleration and would trip immediately.
        if (a->speed >= a->speed_cmd * 0.98f) {
          if (a->home_at_speed_t == 0) a->home_at_speed_t = millis();
          else if (millis() - a->home_at_speed_t >= HOME_BLANK_MS) {
            a->home_armed = true;
            a->sg_hits    = 0;
            a->sg_min     = 1023;   // discard anything sampled while ramping
            a->sg_max     = 0;
          }
        } else {
          a->home_at_speed_t = 0;
        }
        // Still sample during blanking so diagnostics show the ramp too.
        home_stall_detected(a);
      } else if (home_stall_detected(a)) {
        pio_axis_halt(a);                 // already stalled, no point ramping down
        home_restore_driver(a);
        a->position = a->home_offset;     // the stop IS the reference
        a->homed    = true;
        if (a->home_backoff > 0) {
          long backoff_steps = (long)(a->home_backoff * -a->home_dir);
          a->home_phase = HOME_BACKOFF;   // set first: suppresses "done"
          axis_move_steps(a, backoff_steps, a->home_speed * 0.5f);
        } else {
          a->home_phase = HOME_NONE;
          send_homed(a, true, nullptr);
        }
        return;
      }

      if (labs(a->position - a->home_start_pos) >= a->home_max_steps) {
        home_abort(a, "max travel, no stall");
      }
      return;
    }

    case HOME_BACKOFF:
      if (a->state != ST_IDLE) return;
      a->home_phase = HOME_NONE;
      send_homed(a, true, nullptr);
      return;

    default:
      return;
  }
}

// ============================================================================
//  Command parsing
// ============================================================================

int axis_index(const char* n) {
  if (!n) return -1;
  if (n[1] == 0) {
    if (n[0] == 'x' || n[0] == 'X' || n[0] == '0') return 0;
    if (n[0] == 'y' || n[0] == 'Y' || n[0] == '1') return 1;
    if (n[0] == 'z' || n[0] == 'Z' || n[0] == '2') return 2;
  }
  return -1;
}

// units -> steps multiplier for a given axis
float unit_scale(Axis* a, const char* units) {
  if (!units || strcmp(units, "deg") == 0)  return a->steps_per_deg;
  if (strcmp(units, "steps") == 0)          return 1.0f;
  if (strcmp(units, "rev") == 0)            return a->steps_per_deg * 360.0f;
  return NAN;
}

// Collect per-axis values from either {"x":..,"y":..} or
// {"axis":"x","value":..}. Returns false if nothing usable was found.
bool collect_values(JsonDocument& doc, double val[AXIS_COUNT], bool have[AXIS_COUNT]) {
  bool found = false;
  static const char* keys[AXIS_COUNT] = { "x", "y", "z" };

  for (int i = 0; i < AXIS_COUNT; i++) {
    have[i] = false;
    if (!doc[keys[i]].isNull()) {
      val[i]  = doc[keys[i]].as<double>();
      have[i] = true;
      found   = true;
    }
  }
  if (found) return true;

  int idx = axis_index(doc["axis"]);
  if (idx < 0) return false;

  JsonVariant v = doc["value"];
  if (v.isNull()) v = doc["deg"];
  if (v.isNull()) v = doc["steps"];
  if (v.isNull()) v = doc["pos"];
  if (v.isNull()) return false;

  val[idx]  = v.as<double>();
  have[idx] = true;
  return true;
}

void cmd_help() {
  send_info("cmds: ping status pos zero enable move moveto run stop home sensorhome guard stealth sg sgmon config report help");
  send_info("move/moveto: {\"cmd\":\"moveto\",\"x\":90,\"speed\":180,\"units\":\"deg\"}");
  send_info("run: {\"cmd\":\"run\",\"axis\":\"y\",\"speed\":-45}  stop: {\"cmd\":\"stop\"}");
  send_info("sensorhome: {\"cmd\":\"sensorhome\",\"axis\":\"x\",\"sgthrs\":14,\"speed\":30,\"dir\":-1}");
  send_info("guard: {\"cmd\":\"guard\",\"axis\":\"x\",\"on\":true,\"sgthrs\":7} - stall detect while moving");
  send_info("guard faults arrive as {\"type\":\"error\",\"code\":\"stall\"|\"drvFault\"} and abort the move");
  send_info("tune: {\"cmd\":\"sgmon\",\"axis\":\"x\",\"interval\":100} then run at cruise speed and load the axis");
  send_info("config: {\"cmd\":\"config\",\"axis\":\"x\",\"current\":900,\"maxSpeed\":200,\"accel\":1080,\"guardSgthrs\":7}");
}

void process_command(const char* input) {
  if (input[0] == 0) return;

  JsonDocument doc;
  if (deserializeJson(doc, input)) { send_error("JSON parse error"); return; }

  const char* cmd = doc["cmd"];
  if (!cmd) { send_error("missing 'cmd'"); return; }

  // ---- ping / status / pos / help ----
  if (!strcmp(cmd, "ping"))   { send_ack("ping");   return; }
  if (!strcmp(cmd, "status")) { send_status();      return; }
  if (!strcmp(cmd, "pos"))    { send_pos();         return; }
  if (!strcmp(cmd, "help"))   { cmd_help();         return; }

  // ---- zero: define the current position as the origin ----
  if (!strcmp(cmd, "zero")) {
    int idx = axis_index(doc["axis"]);
    for (int i = 0; i < AXIS_COUNT; i++)
      if (idx < 0 || idx == i) axis[i].position = 0;
    send_ack("zero");
    send_pos();
    return;
  }

  // ---- enable / disable drivers ----
  if (!strcmp(cmd, "enable")) {
    bool on  = doc["on"] | true;
    int  idx = axis_index(doc["axis"]);
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (idx >= 0 && idx != i) continue;
      if (!on) {
        home_abort(&axis[i], "disabled");
        pio_axis_halt(&axis[i]);
      }
      driver_power(&axis[i], on);
      if (on) mark_active(&axis[i]);
      else    axis[i].homed = false;   // unpowered rotor can be turned by hand
    }
    send_ack("enable");
    return;
  }

  // ---- stop ----
  if (!strcmp(cmd, "stop")) {
    bool now = doc["now"] | false;
    int  idx = axis_index(doc["axis"]);
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (idx < 0 || idx == i) {
        home_abort(&axis[i], "stopped");   // cancels a homing run outright
        axis_stop(&axis[i], now);
      }
    }
    send_ack("stop");
    return;
  }

  // ---- report interval ----
  if (!strcmp(cmd, "report")) {
    report_interval = doc["interval"] | 0;
    send_ack("report");
    return;
  }

  // ---- move (relative) / moveto (absolute) / home ----
  if (!strcmp(cmd, "move") || !strcmp(cmd, "moveto") || !strcmp(cmd, "home")) {
    bool absolute = strcmp(cmd, "move") != 0;
    bool force    = doc["force"] | false;

    double val[AXIS_COUNT]  = {0, 0, 0};
    bool   have[AXIS_COUNT] = {false, false, false};

    if (!strcmp(cmd, "home")) {
      for (int i = 0; i < AXIS_COUNT; i++) { val[i] = 0; have[i] = true; }
    } else if (!collect_values(doc, val, have)) {
      send_error("no axis values given");
      return;
    }

    const char* units = doc["units"] | "deg";
    float speed_in = doc["speed"] | 0.0f;

    // Validate before touching anything, so a bad command moves nothing.
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (!have[i]) continue;
      if (isnan(unit_scale(&axis[i], units))) { send_error("bad units"); return; }
      if (axis[i].home_phase != HOME_NONE && !force) { send_error("axis homing"); return; }
      if (axis[i].state != ST_IDLE && !force)  { send_error("axis busy");  return; }
      if (REQUIRE_HOMED && !axis[i].homed && !force) {
        send_error("axis not homed"); return;
      }
    }

    for (int i = 0; i < AXIS_COUNT; i++) {
      if (!have[i]) continue;
      Axis* a = &axis[i];
      if (a->home_phase != HOME_NONE) home_abort(a, "superseded");
      float scale = unit_scale(a, units);

      long steps = (long)llround(val[i] * scale);
      if (absolute) steps -= a->position;

      float speed_sps = (speed_in > 0.0f) ? speed_in * scale : a->max_speed;
      axis_move_steps(a, steps, speed_sps);
    }

    send_ack(cmd);
    return;
  }

  // ---- run: constant speed until stopped ----
  if (!strcmp(cmd, "run")) {
    const char* units = doc["units"] | "deg";

    double val[AXIS_COUNT]  = {0, 0, 0};
    bool   have[AXIS_COUNT] = {false, false, false};

    int idx = axis_index(doc["axis"]);
    if (idx >= 0 && !doc["speed"].isNull()) {
      val[idx]  = doc["speed"].as<double>();
      have[idx] = true;
    } else if (!collect_values(doc, val, have)) {
      send_error("no speed given");
      return;
    }

    for (int i = 0; i < AXIS_COUNT; i++) {
      if (!have[i]) continue;
      Axis* a = &axis[i];
      float scale = unit_scale(a, units);
      if (isnan(scale)) { send_error("bad units"); return; }

      if (a->home_phase != HOME_NONE) home_abort(a, "superseded");

      if (fabs(val[i]) < 1e-6) axis_stop(a, false);
      else                     axis_run(a, (float)(val[i] * scale));
    }

    send_ack("run");
    return;
  }

  // ---- guard: stall detection during moves ----
  // {"cmd":"guard","axis":"x","on":true,"sgthrs":7}
  // Omit "axis" to apply to all. Omit "on" to just change the threshold.
  if (!strcmp(cmd, "guard")) {
    int idx = axis_index(doc["axis"]);
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (idx >= 0 && idx != i) continue;
      Axis* a = &axis[i];
      if (!doc["on"].isNull())     a->guard_enabled = doc["on"].as<bool>();
      if (!doc["sgthrs"].isNull()) a->guard_sgthrs  = doc["sgthrs"].as<uint8_t>();
      apply_guard_tcoolthrs(a);
      if (a->guard_enabled && USE_SPREADCYCLE) {
        a->guard_enabled = false;
        send_error("move guard needs StealthChop - set USE_SPREADCYCLE 0");
      }
    }
    send_ack("guard");
    send_status();
    return;
  }

  // ---- stealth: force StealthChop on/off, for StallGuard experiments ----
  // {"cmd":"stealth","axis":"x","on":true}
  if (!strcmp(cmd, "stealth")) {
    int idx = axis_index(doc["axis"]);
    bool on = doc["on"] | true;
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (idx >= 0 && idx != i) continue;
      tmc[i]->en_spreadCycle(!on);
      tmc[i]->TPWMTHRS(0);
      tmc[i]->pwm_autoscale(true);
      tmc[i]->pwm_autograd(true);
      // StallGuard needs TCOOLTHRS above the running velocity to be active.
      tmc[i]->TCOOLTHRS(on ? tcoolthrs_for(&axis[i], axis[i].start_speed) : 0);
    }
    send_ack("stealth");
    send_status();
    return;
  }

  // ---- sensorhome: StallGuard homing ----
  if (!strcmp(cmd, "sensorhome") || !strcmp(cmd, "shome")) {
    int idx = axis_index(doc["axis"]);
    for (int i = 0; i < AXIS_COUNT; i++) {
      if (idx >= 0 && idx != i) continue;
      Axis* a = &axis[i];
      // Per-run overrides, so you can tune without recompiling.
      if (!doc["sgthrs"].isNull())  a->home_sgthrs = doc["sgthrs"].as<uint8_t>();
      if (!doc["speed"].isNull())
        a->home_speed = clampf(doc["speed"].as<float>() * a->steps_per_deg,
                               a->start_speed, a->max_speed);
      if (!doc["current"].isNull()) a->home_current_ma = doc["current"].as<uint16_t>();
      if (!doc["dir"].isNull())     a->home_dir = doc["dir"].as<int>() < 0 ? -1 : 1;
      home_begin(a);
    }
    send_ack("sensorhome");
    return;
  }

  // ---- sg: one-shot StallGuard readout ----
  if (!strcmp(cmd, "sg")) {
    JsonDocument out;
    out["type"] = "sg";
    JsonArray arr = out["axes"].to<JsonArray>();
    for (int i = 0; i < AXIS_COUNT; i++) {
      Axis* a = &axis[i];
      JsonObject o = arr.add<JsonObject>();
      o["name"]       = a->name;
      o["result"]     = tmc[i]->SG_RESULT();
      o["sgthrs"]     = a->home_sgthrs;
      o["trip"]       = (uint16_t)a->home_sgthrs * 2;
      o["guardThrs"]  = a->guard_sgthrs;
      o["guardTrip"]  = (uint16_t)a->guard_sgthrs * 2;
      o["tstep"]      = tmc[i]->TSTEP();
      o["gconf"]      = tmc[i]->GCONF();
      o["drvStatus"]  = tmc[i]->DRV_STATUS();
      o["diag"]       = diag_triggered(a);
      o["moving"]     = (a->state != ST_IDLE);
      o["degS"]       = (a->state == ST_IDLE) ? 0.0f
                        : (a->dir * a->speed / a->steps_per_deg);
      o["rpm"]        = (a->state == ST_IDLE) ? 0.0f : motor_rpm(a, a->speed);
    }
    send_doc(out);
    return;
  }

  // ---- sgmon: stream SG_RESULT for one axis ----
  if (!strcmp(cmd, "sgmon")) {
    sgmon_axis     = axis_index(doc["axis"]);
    sgmon_interval = doc["interval"] | 100;
    if (sgmon_axis < 0) sgmon_interval = 0;
    send_ack("sgmon");
    return;
  }

  // ---- config: change axis parameters at runtime ----
  if (!strcmp(cmd, "config")) {
    int idx = axis_index(doc["axis"]);
    if (idx < 0) { send_error("config needs an axis"); return; }
    Axis* a = &axis[idx];

    if (!doc["current"].isNull()) {
      a->current_ma = doc["current"].as<uint16_t>();
      tmc[idx]->rms_current(a->current_ma);
    }
    if (!doc["microsteps"].isNull()) {
      uint16_t old = a->microsteps;
      a->microsteps = doc["microsteps"].as<uint16_t>();
      tmc[idx]->microsteps(a->microsteps);
      float f = (float)a->microsteps / (float)old;
      a->steps_per_deg *= f;   // keep degrees meaning the same thing
      a->position   = (long)llround(a->position * f);
      a->max_speed  *= f;
      a->accel      *= f;
      a->start_speed *= f;
      // Homing params live in steps too - rescale or homing silently changes
      // character when the microstepping changes. Guard thresholds are raw SG
      // values, not steps, so they are left alone.
      a->home_speed     *= f;
      a->home_backoff   *= f;
      a->home_max_steps  = (long)llround(a->home_max_steps * f);
      a->home_offset     = (long)llround(a->home_offset * f);
      apply_guard_tcoolthrs(a);
    }
    if (!doc["maxSpeed"].isNull())
      a->max_speed = clampf(doc["maxSpeed"].as<float>() * a->steps_per_deg,
                            1.0f, MAX_STEP_RATE_HZ);
    if (!doc["accel"].isNull())
      a->accel = fmaxf(1.0f, doc["accel"].as<float>() * a->steps_per_deg);
    if (!doc["startSpeed"].isNull()) {
      a->start_speed = fmaxf(1.0f, doc["startSpeed"].as<float>() * a->steps_per_deg);
      apply_guard_tcoolthrs(a);
    }
    if (!doc["invert"].isNull())
      a->invert_dir = doc["invert"].as<bool>();

    // --- homing parameters ---
    if (!doc["sgthrs"].isNull()) {
      a->home_sgthrs = doc["sgthrs"].as<uint8_t>();
      tmc[idx]->SGTHRS(a->home_sgthrs);
    }
    if (!doc["homeDir"].isNull())     a->home_dir = doc["homeDir"].as<int>() < 0 ? -1 : 1;
    if (!doc["homeSpeed"].isNull())
      a->home_speed = clampf(doc["homeSpeed"].as<float>() * a->steps_per_deg,
                             a->start_speed, a->max_speed);
    if (!doc["homeCurrent"].isNull()) a->home_current_ma = doc["homeCurrent"].as<uint16_t>();
    if (!doc["homeBackoff"].isNull())
      a->home_backoff = doc["homeBackoff"].as<float>() * a->steps_per_deg;
    if (!doc["homeMaxTravel"].isNull())
      a->home_max_steps = (long)(doc["homeMaxTravel"].as<float>() * a->steps_per_deg);
    if (!doc["homeOffset"].isNull())
      a->home_offset = (long)llround(doc["homeOffset"].as<double>() * a->steps_per_deg);
    if (!doc["diagInvert"].isNull())  a->diag_invert = doc["diagInvert"].as<bool>();

    // --- move guard ---
    if (!doc["guard"].isNull()) {
      a->guard_enabled = doc["guard"].as<bool>();
      apply_guard_tcoolthrs(a);
    }
    if (!doc["guardSgthrs"].isNull())
      a->guard_sgthrs = doc["guardSgthrs"].as<uint8_t>();

    if (!doc["gearRatio"].isNull() || !doc["stepsPerRev"].isNull()) {
      send_error("gearRatio/stepsPerRev are compile-time, edit the macros");
      return;
    }

    send_ack("config");
    send_status();
    return;
  }

  send_error("unknown command");
}

// ============================================================================
//  Setup
// ============================================================================

void setup_axis(int i, const char* name,
                float steps_per_rev, uint16_t microsteps, float gear_ratio,
                bool invert, uint16_t current_ma,
                float max_dps, float accel_dps2, float start_dps,
                uint step_pin, uint dir_pin, uint en_pin,
                uint diag_pin, int8_t home_dir, float home_dps, uint8_t sgthrs,
                uint16_t home_ma, float backoff_deg, float max_travel_deg,
                float offset_deg, bool diag_inv,
                PIO pio, uint sm, uint offset) {
  Axis* a = &axis[i];
  memset(a, 0, sizeof(Axis));

  a->name          = name;
  a->idx           = (uint8_t)i;
  a->microsteps    = microsteps;
  a->invert_dir    = invert;
  a->current_ma    = current_ma;
  a->steps_per_deg = (steps_per_rev * microsteps * gear_ratio) / 360.0f;
  a->max_speed     = clampf(max_dps * a->steps_per_deg, 1.0f, MAX_STEP_RATE_HZ);
  a->accel         = fmaxf(1.0f, accel_dps2 * a->steps_per_deg);
  a->start_speed   = clampf(start_dps * a->steps_per_deg, 1.0f, a->max_speed);
  a->state         = ST_IDLE;
  a->dir           = 1;

  // homing
  a->diag_pin        = diag_pin;
  a->diag_invert     = diag_inv;
  a->home_dir        = home_dir < 0 ? -1 : 1;
  a->home_speed      = clampf(home_dps * a->steps_per_deg, a->start_speed, a->max_speed);
  a->home_sgthrs     = sgthrs;
  a->home_current_ma = home_ma;
  a->home_backoff    = backoff_deg * a->steps_per_deg;
  a->home_max_steps  = (long)(max_travel_deg * a->steps_per_deg);
  a->home_offset     = (long)llround(offset_deg * a->steps_per_deg);
  a->home_phase      = HOME_NONE;
  a->homed           = false;
  a->sg_min          = 1023;
  a->sg_max          = 0;

  // move guard (threshold filled in by the caller after this returns)
  a->guard_enabled   = false;
  a->guard_sg_min    = 1023;
  a->guard_faults    = 0;

  // No DIAG jumper fitted -> the pin floats, so pull it down: reads "not
  // stalled" rather than random.
  pinMode(diag_pin, INPUT_PULLDOWN);

  pio_axis_init(a, pio, sm, offset, step_pin, dir_pin, en_pin);
  driver_power(a, true);
  mark_active(a);
}

// Same call order as the original firmware, which is known to work on this
// board. Additions: the StealthChop PWM setup StallGuard4 depends on, the
// guard's TCOOLTHRS gate, and the link check at the end.
void setup_tmc(int i) {
  TMC2209Stepper* t = tmc[i];
  Axis* a = &axis[i];

  t->begin();
  delay(50);
  t->toff(4);
  t->rms_current(a->current_ma);
  t->microsteps(a->microsteps);
  t->pdn_disable(true);
  t->I_scale_analog(false);
  t->en_spreadCycle(USE_SPREADCYCLE ? true : false);

  // StealthChop autoscaling is required for StallGuard4 to mean anything.
  t->pwm_autoscale(true);
  t->pwm_autograd(true);
  t->TPWMTHRS(0);
  t->semin(0);
  t->SGTHRS(a->home_sgthrs);
  apply_guard_tcoolthrs(a);

  // Confirm the UART link. 0 = OK, 1 = no reply, 2 = all zeroes.
  // If this is non-zero the driver is running on whatever its pins say,
  // not on anything set above - and SG_RESULT will read as garbage, so the
  // move guard is switched off for that axis.
  a->tmc_status = t->test_connection();
  if (a->tmc_status != 0) {
    a->guard_enabled = false;
    JsonDocument doc;
    doc["type"]    = "error";
    doc["message"] = "TMC UART not responding - move guard disabled";
    doc["axis"]    = a->name;
    doc["code"]    = a->tmc_status;
    send_doc(doc);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1500);

  MySerial1.begin(TMC_UART_BAUD);
  delay(100);

  uint offset = pio_add_program(pio0, &stepper_program);   // shared by all 3 SMs

  setup_axis(0, "x", X_STEPS_PER_REV, X_MICROSTEPS, X_GEAR_RATIO, X_INVERT_DIR,
             X_CURRENT_MA, X_MAX_SPEED, X_ACCEL, X_START_SPEED,
             STEPPER_X_STEP_PIN, STEPPER_X_DIR_PIN, STEPPER_X_ENABLE_PIN,
             STEPPER_X_ENDSTOP_PIN, X_HOME_DIR, X_HOME_SPEED, X_HOME_SGTHRS,
             X_HOME_CURRENT_MA, X_HOME_BACKOFF, X_HOME_MAX_TRAVEL,
             X_HOME_OFFSET, X_DIAG_INVERT,
             pio0, 0, offset);

  setup_axis(1, "y", Y_STEPS_PER_REV, Y_MICROSTEPS, Y_GEAR_RATIO, Y_INVERT_DIR,
             Y_CURRENT_MA, Y_MAX_SPEED, Y_ACCEL, Y_START_SPEED,
             STEPPER_Y_STEP_PIN, STEPPER_Y_DIR_PIN, STEPPER_Y_ENABLE_PIN,
             STEPPER_Y_ENDSTOP_PIN, Y_HOME_DIR, Y_HOME_SPEED, Y_HOME_SGTHRS,
             Y_HOME_CURRENT_MA, Y_HOME_BACKOFF, Y_HOME_MAX_TRAVEL,
             Y_HOME_OFFSET, Y_DIAG_INVERT,
             pio0, 1, offset);

  setup_axis(2, "z", Z_STEPS_PER_REV, Z_MICROSTEPS, Z_GEAR_RATIO, Z_INVERT_DIR,
             Z_CURRENT_MA, Z_MAX_SPEED, Z_ACCEL, Z_START_SPEED,
             STEPPER_Z_STEP_PIN, STEPPER_Z_DIR_PIN, STEPPER_Z_ENABLE_PIN,
             STEPPER_Z_ENDSTOP_PIN, Z_HOME_DIR, Z_HOME_SPEED, Z_HOME_SGTHRS,
             Z_HOME_CURRENT_MA, Z_HOME_BACKOFF, Z_HOME_MAX_TRAVEL,
             Z_HOME_OFFSET, Z_DIAG_INVERT,
             pio0, 2, offset);

  // Move guard defaults. Kept out of setup_axis' argument list, which is long
  // enough already.
  static const uint8_t guard_thr[AXIS_COUNT] =
    { X_GUARD_SGTHRS, Y_GUARD_SGTHRS, Z_GUARD_SGTHRS };
  for (int i = 0; i < AXIS_COUNT; i++) {
    axis[i].guard_sgthrs  = guard_thr[i];
    axis[i].guard_enabled = (GUARD_ENABLED_DEFAULT && !USE_SPREADCYCLE);
  }

  for (int i = 0; i < AXIS_COUNT; i++) setup_tmc(i);

  send_info("stepper controller ready - origin set at current position");
  send_info("stall detection: software SG_RESULT poll (HOME_USE_DIAG 0)");
  send_info("idle park: 5 min, clears homed flag");
#if USE_SPREADCYCLE
  send_info("move guard OFF: needs StealthChop (USE_SPREADCYCLE 0)");
#else
  send_info("move guard ON above cruise: aborts move on stall, clears homed");
#endif
  send_status();
}

// ============================================================================
//  Main loop
// ============================================================================

void loop() {
  for (int i = 0; i < AXIS_COUNT; i++) {
    axis_service(&axis[i]);
    home_service(&axis[i]);
    guard_service(&axis[i]);
    idle_service(&axis[i]);
  }

  int guard = 0;
  while (Serial.available() && guard++ < 32) {
    char c = Serial.read();
    if (c == '\n') {
      line_buf[line_len] = 0;
      process_command(line_buf);
      line_len = 0;
      break;                       // service the motors before the next line
    } else if (c != '\r') {
      if (line_len < sizeof(line_buf) - 1) line_buf[line_len++] = c;
      else { line_len = 0; send_error("line too long"); }
    }
  }

  if (report_interval) {
    uint32_t now = millis();
    if (now - last_report >= report_interval) { send_pos(); last_report = now; }
  }

  if (sgmon_interval && sgmon_axis >= 0 &&
      millis() - sgmon_last >= sgmon_interval) {
    sgmon_last = millis();
    Axis* a = &axis[sgmon_axis];
    JsonDocument d;
    d["type"]  = "sgmon";
    d["axis"]  = a->name;
    d["sg"]    = tmc[a->idx]->SG_RESULT();
    d["trip"]  = (uint16_t)a->home_sgthrs * 2;
    d["guardTrip"] = (uint16_t)a->guard_sgthrs * 2;
    d["tstep"] = tmc[a->idx]->TSTEP();
    d["gconf"] = tmc[a->idx]->GCONF();
    d["diag"]  = diag_triggered(a);
    d["degS"]  = a->dir * a->speed / a->steps_per_deg;
    d["rpm"]   = motor_rpm(a, a->speed);
    send_doc(d);
  }
}