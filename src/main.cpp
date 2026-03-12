#include <Arduino.h>
#include <TMCStepper.h>
#include "board.h"
#include <HardwareSerial.h>
#include <ArduinoJson.h>
#include "hardware/pio.h"
#include "hardware/clocks.h"

#define R_SENSE TMC_R_SENSE
#define TMC_ADDR_X TMC_ADDR_STEPPER_X
#define TMC_ADDR_Y TMC_ADDR_STEPPER_Y
#define TMC_ADDR_Z TMC_ADDR_STEPPER_Z

#define STEPPER_MICROSTEPS 256
#define STEPPER_CURRENT_mA NEMA11_RUN_CURRENT_MA
#define FORWARD_DIR HIGH

// RA: 0.9° stepper (400 steps/rev), 360mm wheel, GT2-16T pulley
#define RA_WHEEL_DIAMETER_MM 360.0
#define RA_PULLEY_TEETH 16
#define RA_STEPS_PER_REV 400.0
#define RA_GEAR_RATIO ((PI * RA_WHEEL_DIAMETER_MM) / (RA_PULLEY_TEETH * 2.0))  // 35.34:1
#define STEPS_PER_DEGREE_RA  ((RA_STEPS_PER_REV * STEPPER_MICROSTEPS * RA_GEAR_RATIO) / 360.0)  // ~10,097
#define RA_INVERT_DIR 1  // 1 = inverted, 0 = normal

// DEC: 1.8° stepper (200 steps/rev), 180mm wheel, GT2-16T pulley  
#define DEC_WHEEL_DIAMETER_MM 180.0
#define DEC_PULLEY_TEETH 16
#define DEC_STEPS_PER_REV 200.0
#define DEC_GEAR_RATIO ((PI * DEC_WHEEL_DIAMETER_MM) / (DEC_PULLEY_TEETH * 2.0))  // 17.67:1
#define STEPS_PER_DEGREE_DEC ((DEC_STEPS_PER_REV * STEPPER_MICROSTEPS * DEC_GEAR_RATIO) / 360.0)  // ~2,513
#define DEC_INVERT_DIR 0  // 1 = inverted, 0 = normal

// Hemisphere: 0 = Northern, 1 = Southern
// In Southern hemisphere, tracking direction is reversed
#define HEMISPHERE_SOUTH 0  // Set to 1 if in Southern hemisphere

#define SIDEREAL_RATE_DEG_PER_SEC 0.00417466

UART MySerial1(8, 9, NC, NC);
TMC2209Stepper tmc_x(&MySerial1, R_SENSE, TMC_ADDR_X);
TMC2209Stepper tmc_y(&MySerial1, R_SENSE, TMC_ADDR_Y);
TMC2209Stepper tmc_z(&MySerial1, R_SENSE, TMC_ADDR_Z);

// ============================================================================
// PIO Stepper Program
// ============================================================================
const uint16_t stepper_program_instructions[] = {
  0x80a0, // pull block          ; wait for delay value
  0x6040, // out y, 32           ; move to Y for countdown
  0xe001, // set pins, 1         ; step HIGH
  0xe000, // set pins, 0         ; step LOW
  0x0084, // jmp y--, 4          ; countdown (jump to itself)
  // wrap back to 0
};

const struct pio_program stepper_program = {
  .instructions = stepper_program_instructions,
  .length = 5,
  .origin = -1,
};

// ============================================================================
// PIO Stepper Driver
// ============================================================================
struct PIOStepper {
  PIO pio;
  uint sm;
  uint offset;
  uint step_pin;
  uint dir_pin;
  bool invert_dir;  // Direction inversion flag
  
  volatile bool active;
  volatile bool continuous_mode;
  volatile long target_steps;
  volatile long current_steps;
  volatile int direction;
  volatile double position_deg;
  double steps_per_deg;
  
  uint32_t cached_delay;
  unsigned long move_end_time;
};

PIOStepper stepper_x, stepper_y, stepper_z;

volatile bool tracking_enabled = false;
String tracking_rate = "sidereal";
String inputBuffer = "";
unsigned long lastStatusTime = 0;
#define STATUS_INTERVAL_MS 500

float current_rate_x = 0, current_rate_y = 0, current_rate_z = 0;
unsigned long last_position_update = 0;

// ============================================================================
// PIO Initialization
// ============================================================================
void pio_stepper_program_init(PIOStepper* s, PIO pio, uint sm, uint step_pin, uint dir_pin, bool invert_dir) {
  s->pio = pio;
  s->sm = sm;
  s->step_pin = step_pin;
  s->dir_pin = dir_pin;
  s->invert_dir = invert_dir;
  s->active = false;
  s->continuous_mode = false;
  s->target_steps = 0;
  s->current_steps = 0;
  s->direction = 1;
  s->position_deg = 0;
  s->cached_delay = 1000;
  s->move_end_time = 0;
  
  s->offset = pio_add_program(pio, &stepper_program);
  
  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_set_pins(&c, step_pin, 1);
  sm_config_set_clkdiv(&c, 125.0f);  // 1MHz
  sm_config_set_wrap(&c, s->offset, s->offset + stepper_program.length - 1);
  
  pio_gpio_init(pio, step_pin);
  pio_sm_set_consecutive_pindirs(pio, sm, step_pin, 1, true);
  
  pinMode(dir_pin, OUTPUT);
  digitalWrite(dir_pin, FORWARD_DIR);
  
  pio_sm_init(pio, sm, s->offset, &c);
}

void pio_stepper_set_rate(PIOStepper* s, float steps_per_sec) {
  if (steps_per_sec <= 0) {
    pio_sm_set_enabled(s->pio, s->sm, false);
    s->active = false;
    return;
  }
  
  float period_us = 1000000.0f / steps_per_sec;
  uint32_t delay = (uint32_t)max(1.0f, period_us - 5.0f);
  
  s->cached_delay = delay;
  
  pio_sm_clear_fifos(s->pio, s->sm);
  
  // Fill FIFO (4 entries)
  for (int i = 0; i < 4; i++) {
    pio_sm_put(s->pio, s->sm, delay);
  }
  
  if (!s->active) {
    pio_sm_set_enabled(s->pio, s->sm, true);
    s->active = true;
  }
}

void pio_stepper_stop(PIOStepper* s) {
  pio_sm_set_enabled(s->pio, s->sm, false);
  pio_sm_clear_fifos(s->pio, s->sm);
  s->active = false;
  s->continuous_mode = false;
  s->target_steps = 0;
  s->current_steps = 0;
  s->move_end_time = 0;
}

void pio_stepper_set_direction(PIOStepper* s, int dir) {
  s->direction = dir;
  
  // Apply direction inversion if configured
  int physical_dir = dir;
  if (s->invert_dir) {
    physical_dir = -dir;
  }
  
  digitalWrite(s->dir_pin, physical_dir > 0 ? HIGH : LOW);
}

// Keep PIO FIFOs fed
void refill_pio_fifos() {
  if (stepper_x.active) {
    while (!pio_sm_is_tx_fifo_full(stepper_x.pio, stepper_x.sm)) {
      pio_sm_put(stepper_x.pio, stepper_x.sm, stepper_x.cached_delay);
    }
  }
  if (stepper_y.active) {
    while (!pio_sm_is_tx_fifo_full(stepper_y.pio, stepper_y.sm)) {
      pio_sm_put(stepper_y.pio, stepper_y.sm, stepper_y.cached_delay);
    }
  }
  if (stepper_z.active) {
    while (!pio_sm_is_tx_fifo_full(stepper_z.pio, stepper_z.sm)) {
      pio_sm_put(stepper_z.pio, stepper_z.sm, stepper_z.cached_delay);
    }
  }
}

// ============================================================================
// Position Tracking
// ============================================================================
void update_positions() {
  unsigned long now = micros();
  unsigned long elapsed = now - last_position_update;
  
  if (elapsed > 100000) {  // 100ms max step
    last_position_update = now;
    return;
  }
  
  if (elapsed == 0) return;
  
  last_position_update = now;
  float dt = elapsed / 1000000.0f;
  
  unsigned long now_millis = millis();
  
  // RA Axis
  if (stepper_x.active && current_rate_x > 0) {
    float steps = current_rate_x * dt;
    stepper_x.position_deg += (stepper_x.direction > 0 ? steps : -steps) / stepper_x.steps_per_deg;
    
    while (stepper_x.position_deg >= 360) stepper_x.position_deg -= 360;
    while (stepper_x.position_deg < 0) stepper_x.position_deg += 360;
    
    if (!stepper_x.continuous_mode && now_millis >= stepper_x.move_end_time) {
      pio_stepper_stop(&stepper_x);
      current_rate_x = 0;
    }
  }
  
  // DEC Axis
  if (stepper_y.active && current_rate_y > 0) {
    float steps = current_rate_y * dt;
    stepper_y.position_deg += (stepper_y.direction > 0 ? steps : -steps) / stepper_y.steps_per_deg;
    
    if (!stepper_y.continuous_mode && now_millis >= stepper_y.move_end_time) {
      pio_stepper_stop(&stepper_y);
      current_rate_y = 0;
    }
  }
  
  // Focus Axis
  if (stepper_z.active && current_rate_z > 0) {
    float steps = current_rate_z * dt;
    stepper_z.position_deg += (stepper_z.direction > 0 ? steps : -steps) / stepper_z.steps_per_deg;
    
    if (!stepper_z.continuous_mode && now_millis >= stepper_z.move_end_time) {
      pio_stepper_stop(&stepper_z);
      current_rate_z = 0;
    }
  }
}

// ============================================================================
// TMC Setup
// ============================================================================
void setup_tmc_x() {
  pinMode(STEPPER_X_ENABLE_PIN, OUTPUT);
  digitalWrite(STEPPER_X_ENABLE_PIN, LOW);
  
  tmc_x.begin();
  delay(50);
  tmc_x.toff(4);
  tmc_x.rms_current(STEPPER_CURRENT_mA);
  tmc_x.microsteps(STEPPER_MICROSTEPS);
  tmc_x.pdn_disable(true);
  tmc_x.I_scale_analog(false);
  tmc_x.en_spreadCycle(false);
}

void setup_tmc_y() {
  pinMode(STEPPER_Y_ENABLE_PIN, OUTPUT);
  digitalWrite(STEPPER_Y_ENABLE_PIN, LOW);
  
  tmc_y.begin();
  delay(50);
  tmc_y.toff(4);
  tmc_y.rms_current(STEPPER_CURRENT_mA);
  tmc_y.microsteps(STEPPER_MICROSTEPS);
  tmc_y.pdn_disable(true);
  tmc_y.I_scale_analog(false);
  tmc_y.en_spreadCycle(false);
}

void setup_tmc_z() {
  pinMode(STEPPER_Z_ENABLE_PIN, OUTPUT);
  digitalWrite(STEPPER_Z_ENABLE_PIN, LOW);
  
  tmc_z.begin();
  delay(50);
  tmc_z.toff(4);
  tmc_z.rms_current(STEPPER_CURRENT_mA * 0.7);
  tmc_z.microsteps(STEPPER_MICROSTEPS);
  tmc_z.pdn_disable(true);
  tmc_z.I_scale_analog(false);
  tmc_z.en_spreadCycle(false);
}

// ============================================================================
// JSON Responses
// ============================================================================
void sendAck(const char* cmd, bool success) {
  JsonDocument doc;
  doc["type"] = "ack";
  doc["cmd"] = cmd;
  doc["ok"] = success;
  doc["ts"] = millis();
  serializeJson(doc, Serial);
  Serial.println();
  Serial.flush();
}

void sendError(const char* message) {
  JsonDocument doc;
  doc["type"] = "error";
  doc["message"] = message;
  doc["ts"] = millis();
  serializeJson(doc, Serial);
  Serial.println();
  Serial.flush();
}

void sendPosition() {
  JsonDocument doc;
  doc["type"] = "position";
  doc["ra"] = stepper_x.position_deg;
  doc["dec"] = stepper_y.position_deg;
  doc["focus"] = stepper_z.position_deg;
  doc["moving"] = (stepper_x.active || stepper_y.active || stepper_z.active);
  doc["tracking"] = tracking_enabled;
  doc["ts"] = millis();
  serializeJson(doc, Serial);
  Serial.println();
  Serial.flush();
}

void sendStatus() {
  JsonDocument doc;
  doc["type"] = "status";
  doc["ra"] = stepper_x.position_deg;
  doc["dec"] = stepper_y.position_deg;
  doc["focus"] = stepper_z.position_deg;
  doc["tracking"] = tracking_enabled;
  doc["trackingRate"] = tracking_rate;
  doc["moving"] = (stepper_x.active || stepper_y.active || stepper_z.active);
  doc["hemisphere"] = HEMISPHERE_SOUTH ? "south" : "north";
  doc["ts"] = millis();
  serializeJson(doc, Serial);
  Serial.println();
  Serial.flush();
}

// ============================================================================
// Motion Control
// ============================================================================
void stopAll() {
  pio_stepper_stop(&stepper_x);
  pio_stepper_stop(&stepper_y);
  pio_stepper_stop(&stepper_z);
  current_rate_x = current_rate_y = current_rate_z = 0;
  tracking_enabled = false;
}

void startJog(PIOStepper* s, float* rate_tracker, int direction, int speed) {
  float steps_per_sec = map(speed, 0, 100, 100, 10000);
  
  pio_stepper_set_direction(s, direction);
  s->continuous_mode = true;
  s->current_steps = 0;
  s->target_steps = 0;
  s->move_end_time = 0;
  pio_stepper_set_rate(s, steps_per_sec);
  *rate_tracker = steps_per_sec;
}

void moveSteps(PIOStepper* s, float* rate_tracker, long steps, float slew_rate = 5000) {
  if (steps == 0) return;
  
  pio_stepper_set_direction(s, steps > 0 ? 1 : -1);
  s->continuous_mode = false;
  s->target_steps = abs(steps);
  s->current_steps = 0;
  
  float duration_sec = (float)abs(steps) / slew_rate;
  s->move_end_time = millis() + (unsigned long)(duration_sec * 1000.0) + 50;
  
  pio_stepper_set_rate(s, slew_rate);
  *rate_tracker = slew_rate;
}

void startTracking(const char* rate) {
  tracking_rate = String(rate);
  tracking_enabled = true;
  
  double deg_per_sec = SIDEREAL_RATE_DEG_PER_SEC;
  
  if (strcmp(rate, "lunar") == 0) {
    deg_per_sec *= 0.9673;
  } else if (strcmp(rate, "solar") == 0) {
    deg_per_sec *= 0.9973;
  }
  
  float steps_per_sec = deg_per_sec * STEPS_PER_DEGREE_RA;
  
  // Apply hemisphere correction - tracking direction reverses in Southern hemisphere
  int tracking_dir = HEMISPHERE_SOUTH ? -1 : 1;
  
  pio_stepper_set_direction(&stepper_x, tracking_dir);
  stepper_x.continuous_mode = true;
  stepper_x.move_end_time = 0;
  pio_stepper_set_rate(&stepper_x, steps_per_sec);
  current_rate_x = steps_per_sec;
}

// ============================================================================
// Command Processing
// ============================================================================
void processCommand(const String& input) {
  if (input.length() == 0) return;
  
  JsonDocument doc;
  DeserializationError error = deserializeJson(doc, input);
  
  if (error) {
    sendError("JSON parse error");
    return;
  }
  
  const char* cmd = doc["cmd"];
  if (!cmd) {
    sendError("Missing 'cmd' field");
    return;
  }
  
  // ---- STOP ----
  if (strcmp(cmd, "stop") == 0) {
    stopAll();
    sendAck("stop", true);
    sendStatus();
  }
  
  // ---- JOG ----
  else if (strcmp(cmd, "jog") == 0) {
    const char* dir = doc["dir"] | "stop";
    int speed = doc["speed"] | 50;
    
    if (strcmp(dir, "stop") == 0 || speed == 0) {
      pio_stepper_stop(&stepper_x);
      pio_stepper_stop(&stepper_y);
      current_rate_x = current_rate_y = 0;
      if (tracking_enabled) {
        startTracking(tracking_rate.c_str());
      }
      sendAck("jog", true);
      return;
    }
    
    String d = String(dir);
    
    if (tracking_enabled && (d.indexOf('e') >= 0 || d.indexOf('w') >= 0)) {
      tracking_enabled = false;
    }
    
    if (d.indexOf('n') >= 0) startJog(&stepper_y, &current_rate_y, 1, speed);
    else if (d.indexOf('s') >= 0) startJog(&stepper_y, &current_rate_y, -1, speed);
    
    if (d.indexOf('e') >= 0) startJog(&stepper_x, &current_rate_x, 1, speed);
    else if (d.indexOf('w') >= 0) startJog(&stepper_x, &current_rate_x, -1, speed);
    
    sendAck("jog", true);
  }
  
  // ---- MOVE ----
  else if (strcmp(cmd, "move") == 0) {
    double dra = doc["dra"] | 0.0;
    double ddec = doc["ddec"] | 0.0;
    
    if (dra != 0) {
      long steps = (long)(dra * STEPS_PER_DEGREE_RA);
      moveSteps(&stepper_x, &current_rate_x, steps);
    }
    if (ddec != 0) {
      long steps = (long)(ddec * STEPS_PER_DEGREE_DEC);
      moveSteps(&stepper_y, &current_rate_y, steps);
    }
    
    sendAck("move", true);
  }
  
  // ---- GOTO ----
  else if (strcmp(cmd, "goto") == 0) {
    double ra = doc["ra"] | 0.0;
    double dec = doc["dec"] | 0.0;
    
    double dra = ra - stepper_x.position_deg;
    double ddec = dec - stepper_y.position_deg;
    
    if (dra > 180) dra -= 360;
    if (dra < -180) dra += 360;
    
    long steps_ra = (long)(dra * STEPS_PER_DEGREE_RA);
    long steps_dec = (long)(ddec * STEPS_PER_DEGREE_DEC);
    
    if (steps_ra != 0) moveSteps(&stepper_x, &current_rate_x, steps_ra);
    if (steps_dec != 0) moveSteps(&stepper_y, &current_rate_y, steps_dec);
    
    sendAck("goto", true);
  }
  
  // ---- TRACK ----
  else if (strcmp(cmd, "track") == 0) {
    bool enable = doc["enable"] | true;
    const char* rate = doc["rate"] | "sidereal";
    
    if (enable) {
      startTracking(rate);
    } else {
      pio_stepper_stop(&stepper_x);
      current_rate_x = 0;
      tracking_enabled = false;
    }
    
    sendAck("track", true);
    sendStatus();
  }
  
  // ---- STATUS ----
  else if (strcmp(cmd, "status") == 0) {
    sendStatus();
  }
  
  // ---- POSITION ----
  else if (strcmp(cmd, "position") == 0) {
    sendPosition();
  }
  
  // ---- SET HOME ----
  else if (strcmp(cmd, "setHome") == 0) {
    stepper_x.position_deg = 0;
    stepper_y.position_deg = 0;
    stepper_z.position_deg = 0;
    sendAck("setHome", true);
    sendPosition();
  }
  
  // ---- GO HOME ----
  else if (strcmp(cmd, "goHome") == 0) {
    long steps_ra = (long)(-stepper_x.position_deg * STEPS_PER_DEGREE_RA);
    long steps_dec = (long)(-stepper_y.position_deg * STEPS_PER_DEGREE_DEC);
    
    if (steps_ra != 0) moveSteps(&stepper_x, &current_rate_x, steps_ra);
    if (steps_dec != 0) moveSteps(&stepper_y, &current_rate_y, steps_dec);
    
    sendAck("goHome", true);
  }
  
  // ---- PARK ----
  else if (strcmp(cmd, "park") == 0) {
    stopAll();
    
    long steps_ra = (long)(-stepper_x.position_deg * STEPS_PER_DEGREE_RA);
    long steps_dec = (long)((90.0 - stepper_y.position_deg) * STEPS_PER_DEGREE_DEC);
    
    if (steps_ra != 0) moveSteps(&stepper_x, &current_rate_x, steps_ra);
    if (steps_dec != 0) moveSteps(&stepper_y, &current_rate_y, steps_dec);
    
    sendAck("park", true);
  }
  
  // ---- FOCUS ----
  else if (strcmp(cmd, "focus") == 0) {
    long steps = doc["steps"] | 0;
    if (steps != 0) {
      moveSteps(&stepper_z, &current_rate_z, steps, 2000);
    }
    sendAck("focus", true);
  }
  
  // ---- SET SPEED (direct rate control) ----
  else if (strcmp(cmd, "setSpeed") == 0) {
    const char* axis = doc["axis"] | "x";
    float rate = doc["rate"] | 1000.0f;
    int dir = doc["dir"] | 1;
    
    if (strcmp(axis, "x") == 0 || strcmp(axis, "ra") == 0) {
      pio_stepper_set_direction(&stepper_x, dir);
      stepper_x.continuous_mode = true;
      stepper_x.move_end_time = 0;
      pio_stepper_set_rate(&stepper_x, rate);
      current_rate_x = rate;
    } else if (strcmp(axis, "y") == 0 || strcmp(axis, "dec") == 0) {
      pio_stepper_set_direction(&stepper_y, dir);
      stepper_y.continuous_mode = true;
      stepper_y.move_end_time = 0;
      pio_stepper_set_rate(&stepper_y, rate);
      current_rate_y = rate;
    } else if (strcmp(axis, "z") == 0 || strcmp(axis, "focus") == 0) {
      pio_stepper_set_direction(&stepper_z, dir);
      stepper_z.continuous_mode = true;
      stepper_z.move_end_time = 0;
      pio_stepper_set_rate(&stepper_z, rate);
      current_rate_z = rate;
    }
    
    sendAck("setSpeed", true);
  }
  
  else {
    sendError("Unknown command");
  }
}

// ============================================================================
// Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(2000);
  
  inputBuffer.reserve(256);
  
  MySerial1.begin(115200);
  delay(100);
  
  // Initialize PIO with direction inversion settings
  pio_stepper_program_init(&stepper_x, pio0, 0, STEPPER_X_STEP_PIN, STEPPER_X_DIR_PIN, RA_INVERT_DIR);
  pio_stepper_program_init(&stepper_y, pio0, 1, STEPPER_Y_STEP_PIN, STEPPER_Y_DIR_PIN, DEC_INVERT_DIR);
  pio_stepper_program_init(&stepper_z, pio0, 2, STEPPER_Z_STEP_PIN, STEPPER_Z_DIR_PIN, 0);  // Focus not inverted
  
  stepper_x.steps_per_deg = STEPS_PER_DEGREE_RA;
  stepper_y.steps_per_deg = STEPS_PER_DEGREE_DEC;
  stepper_z.steps_per_deg = STEPS_PER_DEGREE_DEC;
  
  setup_tmc_x();
  setup_tmc_y();
  setup_tmc_z();
  
  last_position_update = micros();
  
  sendStatus();
}

void loop() {
  // Keep PIO FIFOs fed
  refill_pio_fifos();
  
  // Read serial
  int chars_read = 0;
  while (Serial.available() && chars_read < 10) {
    char c = Serial.read();
    chars_read++;
    
    if (c == '\n') {
      processCommand(inputBuffer);
      inputBuffer = "";
    } else if (c != '\r') {
      if (inputBuffer.length() < 512) {
        inputBuffer += c;
      } else {
        inputBuffer = "";
        sendError("Buffer overflow");
      }
    }
  }
  
  // Update position tracking
  update_positions();
  
  // Periodic status
  unsigned long now = millis();
  if (now - lastStatusTime >= STATUS_INTERVAL_MS) {
    sendPosition();
    lastStatusTime = now;
  }
}