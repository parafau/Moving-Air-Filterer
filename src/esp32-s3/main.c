/**
 * ============================================================================
 * PROJECT: Autonomous Air-Cleaning Mobile Robot (AMR) - Team RAW (05 OpenForge)
 * BOARD:   ESP32-S3 DevKitC (WROOM-1)
 * CONTROL: Interval Type-2 Fuzzy-PID Dual-Mode Controller (T2FPDC)
 *          based on Chiu et al. (Symmetry 2025, 17, 1088) for 6 Angled IRs
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <DHT.h>

// ============================================================================
// 1. USER CONFIGURATION & WI-FI / CLOUD CREDENTIALS
// ============================================================================
const char* WIFI_SSID           = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD       = "YOUR_WIFI_PASSWORD";
const char* THINGSPEAK_API_KEY  = "YOUR_THINGSPEAK_WRITE_API_KEY";

#define FOLLOW_LEFT_WALL          true   // true = Left Wall Following; false = Right Wall Following
#define PAUSE_IN_POLLUTED_ZONE    true   // true = Stop & scrub air when PM2.5 > 130 ug/m3 (Paper Sec 5.3)

// ============================================================================
// 2. EXACT GPIO ALLOCATION (MATCHING YOUR HARDWARE TABLE)
// ============================================================================

// --- L298 Driver 1: Left & Right Main Drive Motors (Left PCB Side: 4, 5, 6, 7, 15, 16) ---
#define L1_ENA_PIN                4      // Left Motor PWM Speed
#define L1_IN1_PIN                5      // Left Motor Direction 1
#define L1_IN2_PIN                6      // Left Motor Direction 2
#define L1_IN3_PIN                7      // Right Motor Direction 1
#define L1_IN4_PIN                15     // Right Motor Direction 2
#define L1_ENB_PIN                16     // Right Motor PWM Speed

// --- L298 Driver 2: Center Wheel Motor & Purifier Fan (Left PCB Side: 9, 10, 11, 12, 13, 14) ---
#define L2_ENA_PIN                9      // Center Wheel Motor PWM Speed
#define L2_IN1_PIN                10     // Center Wheel Direction 1
#define L2_IN2_PIN                11     // Center Wheel Direction 2
#define L2_IN3_PIN                12     // Purifier Fan Direction 1 (HIGH)
#define L2_IN4_PIN                13     // Purifier Fan Direction 2 (LOW)
#define L2_ENB_PIN                14     // Purifier Fan PWM Speed (OFF / LOW / MEDIUM / HIGH)

// --- Environmental Sensors (Left PCB Side) ---
#define MQ_SENSOR_PIN             8      // GPIO 8 (ADC1_CH7) - MQ Gas Sensor Analog Input
#define DHT_PIN                   3      // GPIO 3 - DHT11 / DHT22 Data Pin
#define DHT_TYPE                  DHT11  // Change to DHT22 if using white DHT22 module
#define PM25_TXD_PIN              17     // GPIO 17 (U1_TXD) - ESP32 TX to PM2.5 RX
#define PM25_RXD_PIN              18     // GPIO 18 (U1_RXD) - ESP32 RX to PM2.5 TX

// --- 6 Angled IR Obstacle Sensors (Right PCB Side: 2, 21, 38, 43, 44, 46) ---
// Ordered Left-to-Right along the front perimeter: S0 (Far-Left) to S5 (Far-Right)
#define IR_1_PIN                  2      // S0: Far-Left IR
#define IR_2_PIN                  21     // S1: Mid-Left IR
#define IR_3_PIN                  38     // S2: Front-Left IR
#define IR_4_PIN                  43     // S3: Front-Right IR
#define IR_5_PIN                  44     // S4: Mid-Right IR
#define IR_6_PIN                  46     // S5: Far-Right IR

const uint8_t IR_PINS[6] = {
  IR_1_PIN, IR_2_PIN, IR_3_PIN, IR_4_PIN, IR_5_PIN, IR_6_PIN
};

// --- Quadrature Wheel Encoders & Fan Encoder (Right PCB Side) ---
#define ENC1_LEFT_A_PIN           39     // Encoder 1 (Left Wheel) Channel A
#define ENC1_LEFT_B_PIN           40     // Encoder 1 (Left Wheel) Channel B
#define ENC2_RIGHT_A_PIN          41     // Encoder 2 (Right Wheel) Channel A
#define ENC2_RIGHT_B_PIN          42     // Encoder 2 (Right Wheel) Channel B
#define ENC3_CENTER_A_PIN         47     // Encoder 3 (Center Wheel) Channel A
#define ENC3_CENTER_B_PIN         48     // Encoder 3 (Center Wheel) Channel B
#define FAN_ENC_PIN               1      // Fan Encoder (Tachometer Pulse Input)

// --- PWM Settings ---
#define PWM_FREQ                  5000
#define PWM_RESOLUTION            8      // 8-bit: 0 - 255 duty cycle
#define CH_MOTOR_L                0
#define CH_MOTOR_R                1
#define CH_MOTOR_C                2
#define CH_FAN                    3

// ============================================================================
// 3. RESEARCH PAPER (CHIU ET AL., 2025) T2FPDC PARAMETERS
// ============================================================================
#define CONTROL_DT_MS             40     // Sampling time dt = 40 ms (Paper Sec 4.3)
const float DT_SEC              = 0.04f;

// Desired Wall-Following Reference Distances (mm) & Dual-Mode Threshold K
const float REF_D0              = 200.0f; // Desired distance to wall d0 = 200 mm (Paper Sec 4.3)
const float REF_D1              = 450.0f; // Reference mid-angle distance d1 = 450 mm
const float REF_D2              = 450.0f; // Reference front distance d2 = 450 mm
const float SWITCH_THRESHOLD_K  = 450.0f; // Dual-mode switching threshold K = 450 mm (Paper Eq. 15)

// Discrete PID Controller Gains (Paper Sec 4.3)
const float PID_KP              = 1.5f;
const float PID_KI              = 0.7f;
const float PID_KD              = 0.0025f;
const float PRESET_SPEED_V1     = 100.0f; // Average forward speed v1 = 100 mm/s (Paper Eq. 1)

// Interval Type-2 Fuzzy Logic Controller (IT2FLC) Parameters (Paper Sec 4.3)
// Mapped to error space e = S - 450 mm (where a=200->-250, b=450->0, c=700->+250)
const float IT2_A               = -250.0f;
const float IT2_B               = 0.0f;
const float IT2_C               = 250.0f;
const float IT2_RHO             = 0.7f;   // Lower membership scaling factor rho = 0.7

// Type-1 Singleton Consequent Wheel Velocities (mm/s): B = -100, Z = 0, F = +100 (Paper Fig. 5)
const float OUT_B               = -100.0f;
const float OUT_Z               = 0.0f;
const float OUT_F               = 100.0f;

// Table 2 of Paper: 9 Fuzzy Rules for IT2FLC
// Antecedents: 0 = NE (Negative Error), 1 = ZE (Zero Error), 2 = PE (Positive Error)
struct FuzzyRule {
  uint8_t e1_set;
  uint8_t e2_set;
  float vlm_singleton;
  float vrm_singleton;
};

const FuzzyRule IT2_RULES[9] = {
  {0, 0, OUT_F, OUT_B}, // Rule 1: e1=NE, e2=NE -> vlm=F, vrm=B
  {0, 1, OUT_F, OUT_Z}, // Rule 2: e1=NE, e2=ZE -> vlm=F, vrm=Z
  {0, 2, OUT_F, OUT_Z}, // Rule 3: e1=NE, e2=PE -> vlm=F, vrm=Z
  {1, 0, OUT_F, OUT_B}, // Rule 4: e1=ZE, e2=NE -> vlm=F, vrm=B
  {1, 1, OUT_F, OUT_F}, // Rule 5: e1=ZE, e2=ZE -> vlm=F, vrm=F
  {1, 2, OUT_Z, OUT_F}, // Rule 6: e1=ZE, e2=PE -> vlm=Z, vrm=F
  {2, 0, OUT_F, OUT_Z}, // Rule 7: e1=PE, e2=NE -> vlm=F, vrm=Z
  {2, 1, OUT_Z, OUT_F}, // Rule 8: e1=PE, e2=ZE -> vlm=Z, vrm=F
  {2, 2, OUT_Z, OUT_F}  // Rule 9: e1=PE, e2=PE -> vlm=Z, vrm=F
};

// Odometry Constants (Paper Eq. 1)
const float WHEEL_BASE_H_MM     = 260.0f; // Distance H between left and right wheels (mm)
const float MM_PER_ENC_TICK     = 1.25f;  // Linear wheel travel (mm) per encoder pulse

// Air Quality Thresholds (Matches PPT Slide 3 & Paper Sec 5.2: 50 & 130 ug/m3)
const float PM25_SAFE_MAX       = 50.0f;  // <= 50 ug/m3 (0.05 mg/m3): Safe Zone (Fan OFF)
const float PM25_MODERATE_MAX   = 130.0f; // > 130 ug/m3 (0.13 mg/m3): Dangerous Zone (Fan HIGH)
const int   GAS_DANGER_RAW      = 2200;   // MQ Sensor 12-bit ADC threshold

// ============================================================================
// 4. GLOBAL STATE VARIABLES
// ============================================================================
DHT dht(DHT_PIN, DHT_TYPE);
WebServer server(80);

// Sensor Data
float    ir_dist_mm[6]   = {650.0f, 650.0f, 650.0f, 650.0f, 650.0f, 650.0f};
bool     ir_blocked[6]   = {false, false, false, false, false, false};
uint16_t pm1_0_ugm3      = 0;
uint16_t pm2_5_ugm3      = 0;
uint16_t pm10_ugm3       = 0;
int      mq_adc_raw      = 0;
float    temperature_c   = 25.0f;
float    humidity_pct    = 50.0f;

// Controller & Motor States
float  pid_v2_prev       = 0.0f;
float  e0_prev1          = 0.0f;
float  e0_prev2          = 0.0f;
float  cmd_vlm           = 0.0f; // Left wheel target velocity (-100 to +100 mm/s)
float  cmd_vrm           = 0.0f; // Right wheel target velocity (-100 to +100 mm/s)
bool   bot_on            = true;  // false = asleep: sensors, motors and fan stopped (set from the app)
String active_nav_mode   = "STANDBY";
String fan_speed_label   = "OFF";
uint8_t fan_pwm_duty     = 0;

// Quadrature Encoder & Fan Tachometer Counters
volatile long enc1_left_ticks   = 0;
volatile long enc2_right_ticks  = 0;
volatile long enc3_center_ticks = 0;
volatile unsigned long fan_pulse_count = 0;

long  prev_enc1_left     = 0;
long  prev_enc2_right    = 0;
float robot_x_mm         = 0.0f;
float robot_y_mm         = 0.0f;
float robot_theta_rad    = 0.0f;
uint16_t fan_rpm         = 0;

// Loop Timers
unsigned long last_control_ms    = 0;
unsigned long last_env_read_ms   = 0;
unsigned long last_thingspeak_ms = 0;

// ============================================================================
// 5. INTERRUPT SERVICE ROUTINES (QUADRATURE ENCODERS 1-3 & FAN ENCODER)
// ============================================================================
void IRAM_ATTR onEnc1LeftISR() {
  if (digitalRead(ENC1_LEFT_B_PIN) == LOW) enc1_left_ticks++;
  else enc1_left_ticks--;
}

void IRAM_ATTR onEnc2RightISR() {
  if (digitalRead(ENC2_RIGHT_B_PIN) == LOW) enc2_right_ticks++;
  else enc2_right_ticks--;
}

void IRAM_ATTR onEnc3CenterISR() {
  if (digitalRead(ENC3_CENTER_B_PIN) == LOW) enc3_center_ticks++;
  else enc3_center_ticks--;
}

void IRAM_ATTR onFanEncoderISR() {
  fan_pulse_count++;
}

// Cross-version PWM helper (compatible with ESP32 Arduino Core v2.x and v3.x)
void writePWM(uint8_t pin, uint8_t channel, uint8_t duty) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void setupPWMChannel(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttach(pin, PWM_FREQ, PWM_RESOLUTION);
#else
  ledcSetup(channel, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(pin, channel);
#endif
}

// ============================================================================
// 6. SENSOR READING FUNCTIONS (IR 1-6, UART PM2.5, MQ GAS, DHT)
// ============================================================================
void readIRSensors() {
  for (int i = 0; i < 6; i++) {
    // Standard LM393 IR Obstacle Module: LOW = Obstacle Detected, HIGH = Path Clear
    int state = digitalRead(IR_PINS[i]);
    ir_blocked[i] = (state == LOW);

    // Smooth continuous virtual distance (mm) over 40 ms steps for T2FPDC stability
    float target_mm = ir_blocked[i] ? 150.0f : 650.0f;
    ir_dist_mm[i] = 0.72f * ir_dist_mm[i] + 0.28f * target_mm;
  }
}

// Non-blocking UART Parser for Plantower PMS5003 / PMS7003 on GPIO 17/18
void readPM25UARTSensor() {
  while (Serial1.available() >= 32) {
    if (Serial1.read() == 0x42) {
      if (Serial1.peek() == 0x4D) {
        uint8_t buf[31];
        Serial1.readBytes(buf, 31); // buf[0] is 0x4D

        uint16_t checksum = 0x42;
        for (int i = 0; i < 29; i++) {
          checksum += buf[i];
        }
        uint16_t frame_sum = ((uint16_t)buf[29] << 8) | buf[30];

        if (checksum == frame_sum) {
          // Atmospheric environment PM1.0, PM2.5, PM10 (ug/m3)
          pm1_0_ugm3 = ((uint16_t)buf[9]  << 8) | buf[10];
          pm2_5_ugm3 = ((uint16_t)buf[11] << 8) | buf[12];
          pm10_ugm3  = ((uint16_t)buf[13] << 8) | buf[14];
        }
      }
    }
  }
}

void readEnvironmentalSensors() {
  // 1. Read MQ Gas Sensor on GPIO 8 (ADC1_CH7)
  mq_adc_raw = analogRead(MQ_SENSOR_PIN);

  // 2. Read DHT Temperature & Humidity on GPIO 3
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t)) temperature_c = t;
  if (!isnan(h)) humidity_pct  = h;

  // 3. Compute Fan RPM from Fan Encoder on GPIO 1 (assuming 2 pulses per revolution)
  noInterrupts();
  unsigned long pulses = fan_pulse_count;
  fan_pulse_count = 0;
  interrupts();
  fan_rpm = (uint16_t)((pulses * 60UL) / 2UL);
}

// ============================================================================
// 7. TYPE-2 FUZZY LOGIC & PID DUAL-MODE CONTROLLER (T2FPDC - CHIU ET AL. 2025)
// ============================================================================

// Equation (10): Interval Type-2 Upper Membership Functions [NE, ZE, PE]
void computeUpperMemberships(float x, float mu_up[3]) {
  // NE (Negative Error)
  if (x <= IT2_A) {
    mu_up[0] = 1.0f;
  } else if (x < IT2_B) {
    mu_up[0] = (IT2_B - x) / (IT2_B - IT2_A);
  } else {
    mu_up[0] = 0.0f;
  }

  // ZE (Zero Error)
  if (x > IT2_A && x <= IT2_B) {
    mu_up[1] = 1.0f - ((IT2_B - x) / (IT2_B - IT2_A));
  } else if (x > IT2_B && x <= IT2_C) {
    mu_up[1] = (IT2_C - x) / (IT2_C - IT2_B);
  } else {
    mu_up[1] = 0.0f;
  }

  // PE (Positive Error)
  if (x <= IT2_B) {
    mu_up[2] = 0.0f;
  } else if (x < IT2_C) {
    mu_up[2] = 1.0f - ((IT2_C - x) / (IT2_C - IT2_B));
  } else {
    mu_up[2] = 1.0f;
  }
}

// Equations (11)-(14): IT2FLC Inference & Nagar-Bardini Type-Reduction
void evaluateIT2FLC(float e1, float e2, float &out_vlm, float &out_vrm) {
  float mu1_up[3], mu2_up[3];
  float mu1_low[3], mu2_low[3];

  computeUpperMemberships(e1, mu1_up);
  computeUpperMemberships(e2, mu2_up);

  for (int j = 0; j < 3; j++) {
    mu1_low[j] = IT2_RHO * mu1_up[j];
    mu2_low[j] = IT2_RHO * mu2_up[j];
  }

  float sum_f_up = 0.0f, sum_f_low = 0.0f;
  float num_vlm_up = 0.0f, num_vlm_low = 0.0f;
  float num_vrm_up = 0.0f, num_vrm_low = 0.0f;

  for (int i = 0; i < 9; i++) {
    uint8_t s1 = IT2_RULES[i].e1_set;
    uint8_t s2 = IT2_RULES[i].e2_set;

    float f_up  = mu1_up[s1]  * mu2_up[s2];
    float f_low = mu1_low[s1] * mu2_low[s2];

    sum_f_up    += f_up;
    sum_f_low   += f_low;

    num_vlm_up  += f_up  * IT2_RULES[i].vlm_singleton;
    num_vlm_low += f_low * IT2_RULES[i].vlm_singleton;

    num_vrm_up  += f_up  * IT2_RULES[i].vrm_singleton;
    num_vrm_low += f_low * IT2_RULES[i].vrm_singleton;
  }

  if (sum_f_up > 1e-6f && sum_f_low > 1e-6f) {
    float vlm_low = num_vlm_low / sum_f_low;
    float vlm_up  = num_vlm_up  / sum_f_up;
    out_vlm = 0.5f * (vlm_low + vlm_up);

    float vrm_low = num_vrm_low / sum_f_low;
    float vrm_up  = num_vrm_up  / sum_f_up;
    out_vrm = 0.5f * (vrm_low + vrm_up);
  } else {
    out_vlm = OUT_F;
    out_vrm = OUT_F;
  }
}

// Equation (18): Discrete Incremental PID Controller for Straight Wall Tracking
void evaluatePID(float e0, float &out_vlm, float &out_vrm) {
  float delta_p = PID_KP * (e0 - e0_prev1);
  float delta_i = PID_KI * e0 * DT_SEC;
  float delta_d = PID_KD * ((e0 - 2.0f * e0_prev1 + e0_prev2) / DT_SEC);

  float v2 = pid_v2_prev + delta_p + delta_i + delta_d;
  v2 = constrain(v2, -200.0f, 200.0f);

  e0_prev2    = e0_prev1;
  e0_prev1    = e0;
  pid_v2_prev = v2;

  out_vlm = constrain(PRESET_SPEED_V1 - 0.5f * v2, -100.0f, 100.0f);
  out_vrm = constrain(PRESET_SPEED_V1 + 0.5f * v2, -100.0f, 100.0f);
}

// Master Autonomous Navigation Routine (Every 40 ms)
void runAutonomousNavigation() {
  // 1. Active Air Scrubbing Stop in Hazardous Zone (Paper Sec 5.3)
#if PAUSE_IN_POLLUTED_ZONE
  if (pm2_5_ugm3 > PM25_MODERATE_MAX || mq_adc_raw > GAS_DANGER_RAW) {
    cmd_vlm = 0.0f;
    cmd_vrm = 0.0f;
    active_nav_mode = "ACTIVE_AIR_SCRUB_STOP";
    return;
  }
#endif

  // 2. Close-Range Front Obstacle Reflex (IR 3 [Front-Left] & IR 4 [Front-Right])
  if (ir_blocked[2] && ir_blocked[3]) {
    float left_clearance  = ir_dist_mm[0] + ir_dist_mm[1];
    float right_clearance = ir_dist_mm[4] + ir_dist_mm[5];
    if (left_clearance > right_clearance) {
      cmd_vlm = -80.0f;
      cmd_vrm =  80.0f;
      active_nav_mode = "REFLEX_PIVOT_LEFT";
    } else {
      cmd_vlm =  80.0f;
      cmd_vrm = -80.0f;
      active_nav_mode = "REFLEX_PIVOT_RIGHT";
    }
    return;
  }

  // 3. T2FPDC Dual-Mode Wall Following & Obstacle Avoidance (Paper Sec 3.1 - 3.3)
#if FOLLOW_LEFT_WALL
  float e0 = ir_dist_mm[0] - REF_D0;                             // Eq. (4): S0 (IR 1)
  float e1 = ir_dist_mm[1] - REF_D1;                             // Eq. (6): S1 (IR 2)
  float front_min = min(ir_dist_mm[2], ir_dist_mm[3]);           // min(S2, S3) (IR 3, IR 4)
  float e2 = front_min - REF_D2;                                 // Eq. (7)
  float min_lateral = min(ir_dist_mm[1], front_min);

  // Dual-Mode Switching Rule (Equation 15)
  if (min_lateral < SWITCH_THRESHOLD_K) {
    evaluateIT2FLC(e1, e2, cmd_vlm, cmd_vrm);
    active_nav_mode = "IT2FLC_LEFT_WALL";
  } else {
    evaluatePID(e0, cmd_vlm, cmd_vrm);
    active_nav_mode = "PID_LEFT_WALL";
  }
#else
  // Symmetrical Right Wall Following (Paper Remark 2) using S5 (IR 6), S4 (IR 5)
  float e5  = REF_D0 - ir_dist_mm[5];                            // Eq. (5)
  float e1r = ir_dist_mm[4] - REF_D1;
  float front_min = min(ir_dist_mm[2], ir_dist_mm[3]);
  float e2r = front_min - REF_D2;
  float min_lateral = min(ir_dist_mm[4], front_min);

  if (min_lateral < SWITCH_THRESHOLD_K) {
    evaluateIT2FLC(e1r, e2r, cmd_vrm, cmd_vlm);
    active_nav_mode = "IT2FLC_RIGHT_WALL";
  } else {
    evaluatePID(e5, cmd_vlm, cmd_vrm);
    active_nav_mode = "PID_RIGHT_WALL";
  }
#endif
}

// ============================================================================
// 8. L298 DRIVER 1 & 2 ACTUATION, ODOMETRY & SMART FAN CONTROL
// ============================================================================
void applyMotorSpeeds(float vlm_mms, float vrm_mms) {
  auto speedToDuty = [](float spd) -> uint8_t {
    float abs_spd = fabs(spd);
    if (abs_spd < 5.0f) return 0;
    return (uint8_t)constrain(map((long)abs_spd, 5, 100, 75, 255), 0, 255);
  };

  // --- L298 Driver 1 Channel A: Left Wheel Motor (GPIO 4, 5, 6) ---
  if (vlm_mms > 5.0f) {
    digitalWrite(L1_IN1_PIN, HIGH);
    digitalWrite(L1_IN2_PIN, LOW);
  } else if (vlm_mms < -5.0f) {
    digitalWrite(L1_IN1_PIN, LOW);
    digitalWrite(L1_IN2_PIN, HIGH);
  } else {
    digitalWrite(L1_IN1_PIN, LOW);
    digitalWrite(L1_IN2_PIN, LOW);
  }
  writePWM(L1_ENA_PIN, CH_MOTOR_L, speedToDuty(vlm_mms));

  // --- L298 Driver 1 Channel B: Right Wheel Motor (GPIO 7, 15, 16) ---
  if (vrm_mms > 5.0f) {
    digitalWrite(L1_IN3_PIN, HIGH);
    digitalWrite(L1_IN4_PIN, LOW);
  } else if (vrm_mms < -5.0f) {
    digitalWrite(L1_IN3_PIN, LOW);
    digitalWrite(L1_IN4_PIN, HIGH);
  } else {
    digitalWrite(L1_IN3_PIN, LOW);
    digitalWrite(L1_IN4_PIN, LOW);
  }
  writePWM(L1_ENB_PIN, CH_MOTOR_R, speedToDuty(vrm_mms));

  // --- L298 Driver 2 Channel A: Center Wheel Motor (GPIO 9, 10, 11) ---
  // Assists forward/backward traction based on average linear velocity v1
  float v_center = 0.5f * (vlm_mms + vrm_mms);
  if (v_center > 5.0f) {
    digitalWrite(L2_IN1_PIN, HIGH);
    digitalWrite(L2_IN2_PIN, LOW);
  } else if (v_center < -5.0f) {
    digitalWrite(L2_IN1_PIN, LOW);
    digitalWrite(L2_IN2_PIN, HIGH);
  } else {
    digitalWrite(L2_IN1_PIN, LOW);
    digitalWrite(L2_IN2_PIN, LOW);
  }
  writePWM(L2_ENA_PIN, CH_MOTOR_C, speedToDuty(v_center));
}

// Equation (1) of Paper: Dead-Reckoning Odometry via Quadrature Encoders
void updateOdometry() {
  noInterrupts();
  long curr_l = enc1_left_ticks;
  long curr_r = enc2_right_ticks;
  interrupts();

  long dl_ticks = curr_l - prev_enc1_left;
  long dr_ticks = curr_r - prev_enc2_right;
  prev_enc1_left  = curr_l;
  prev_enc2_right = curr_r;

  float dist_l_mm = dl_ticks * MM_PER_ENC_TICK;
  float dist_r_mm = dr_ticks * MM_PER_ENC_TICK;

  float delta_s     = 0.5f * (dist_l_mm + dist_r_mm);
  float delta_theta = (dist_r_mm - dist_l_mm) / WHEEL_BASE_H_MM;

  robot_x_mm      += sin(robot_theta_rad) * delta_s;
  robot_y_mm      += cos(robot_theta_rad) * delta_s;
  robot_theta_rad += delta_theta;

  while (robot_theta_rad >  PI) robot_theta_rad -= TWO_PI;
  while (robot_theta_rad < -PI) robot_theta_rad += TWO_PI;
}

// Smart Purifier Fan Control via L298 Driver 2 Channel B (GPIO 12, 13, 14)
void updatePurifierFan() {
  if (pm2_5_ugm3 > PM25_MODERATE_MAX || mq_adc_raw > GAS_DANGER_RAW) {
    // Dangerous Air Quality (> 130 ug/m3 or High Gas): HIGH Speed (100%)
    fan_pwm_duty    = 255;
    fan_speed_label = "HIGH";
  } else if (pm2_5_ugm3 > 75) {
    // Moderate Air Quality (76 - 130 ug/m3): MEDIUM Speed (~70%)
    fan_pwm_duty    = 180;
    fan_speed_label = "MEDIUM";
  } else if (pm2_5_ugm3 > PM25_SAFE_MAX) {
    // Slightly Elevated (51 - 75 ug/m3): LOW Speed (~45%)
    fan_pwm_duty    = 115;
    fan_speed_label = "LOW";
  } else {
    // Clean Air (<= 50 ug/m3): Fan OFF
    fan_pwm_duty    = 0;
    fan_speed_label = "OFF";
  }

  if (fan_pwm_duty > 0) {
    digitalWrite(L2_IN3_PIN, HIGH);
    digitalWrite(L2_IN4_PIN, LOW);
  } else {
    digitalWrite(L2_IN3_PIN, LOW);
    digitalWrite(L2_IN4_PIN, LOW);
  }
  writePWM(L2_ENB_PIN, CH_FAN, fan_pwm_duty);
}

// ============================================================================
// 9. MOBILE APP REST API & THINGSPEAK CLOUD LOGGING
// ============================================================================
void setupWebServer() {
  server.on("/power", HTTP_POST, []() {
    bot_on = server.arg("plain").indexOf("true") >= 0;   // body: {"on": true} or {"on": false}
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", String("{\"on\":") + (bot_on ? "true" : "false") + "}");
  });

  server.on("/status", HTTP_GET, []() {
    if (!bot_on) {  // asleep: no sensor values
      server.sendHeader("Access-Control-Allow-Origin", "*");
      server.send(200, "application/json", "{\"on\":false}");
      return;
    }
    String json = "{\"on\":true,";
    json += "\"pm1_0_ugm3\":" + String(pm1_0_ugm3) + ",";
    json += "\"pm2_5_ugm3\":" + String(pm2_5_ugm3) + ",";
    json += "\"pm10_ugm3\":" + String(pm10_ugm3) + ",";
    json += "\"mq_gas_raw\":" + String(mq_adc_raw) + ",";
    json += "\"temp_c\":" + String(temperature_c, 1) + ",";
    json += "\"humidity_pct\":" + String(humidity_pct, 1) + ",";
    json += "\"fan_speed\":\"" + fan_speed_label + "\",";
    json += "\"fan_rpm\":" + String(fan_rpm) + ",";
    json += "\"nav_mode\":\"" + active_nav_mode + "\",";
    json += "\"x_mm\":" + String(robot_x_mm, 0) + ",";
    json += "\"y_mm\":" + String(robot_y_mm, 0) + ",";
    json += "\"ir_mm\":[" +
            String(ir_dist_mm[0], 0) + "," + String(ir_dist_mm[1], 0) + "," +
            String(ir_dist_mm[2], 0) + "," + String(ir_dist_mm[3], 0) + "," +
            String(ir_dist_mm[4], 0) + "," + String(ir_dist_mm[5], 0) + "]";
    json += "}";
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", json);
  });

  server.begin();
}

void uploadToThingSpeak() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (String(THINGSPEAK_API_KEY) == "YOUR_THINGSPEAK_WRITE_API_KEY") return;

  HTTPClient http;
  String url = "http://api.thingspeak.com/update?api_key=" + String(THINGSPEAK_API_KEY) +
               "&field1=" + String(pm2_5_ugm3) +
               "&field2=" + String(pm10_ugm3) +
               "&field3=" + String(mq_adc_raw) +
               "&field4=" + String(temperature_c, 1) +
               "&field5=" + String(humidity_pct, 1) +
               "&field6=" + String(fan_pwm_duty);
  http.begin(url);
  http.setTimeout(1500);
  http.GET();
  http.end();
}

// ============================================================================
// 10. ARDUINO SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  // Initialize UART1 for PM2.5 Sensor on GPIO 18 (RX) and GPIO 17 (TX)
  Serial1.begin(9600, SERIAL_8N1, PM25_RXD_PIN, PM25_TXD_PIN);

  analogReadResolution(12);
  pinMode(MQ_SENSOR_PIN, INPUT);

  // Configure IR 1-6 Pins (GPIO 2, 21, 38, 43, 44, 46)
  // Calling pinMode on 43 & 44 after Serial.begin() ensures they act as Digital Inputs
  for (int i = 0; i < 6; i++) {
    pinMode(IR_PINS[i], INPUT);
  }

  // Configure L298 Driver 1 & Driver 2 Direction Pins
  pinMode(L1_IN1_PIN, OUTPUT);
  pinMode(L1_IN2_PIN, OUTPUT);
  pinMode(L1_IN3_PIN, OUTPUT);
  pinMode(L1_IN4_PIN, OUTPUT);

  pinMode(L2_IN1_PIN, OUTPUT);
  pinMode(L2_IN2_PIN, OUTPUT);
  pinMode(L2_IN3_PIN, OUTPUT);
  pinMode(L2_IN4_PIN, OUTPUT);

  // Configure L298 Driver 1 & Driver 2 PWM Channels
  setupPWMChannel(L1_ENA_PIN, CH_MOTOR_L);
  setupPWMChannel(L1_ENB_PIN, CH_MOTOR_R);
  setupPWMChannel(L2_ENA_PIN, CH_MOTOR_C);
  setupPWMChannel(L2_ENB_PIN, CH_FAN);

  // Configure Wheel Encoders 1, 2, 3 & Fan Encoder
  pinMode(ENC1_LEFT_A_PIN,   INPUT_PULLUP);
  pinMode(ENC1_LEFT_B_PIN,   INPUT_PULLUP);
  pinMode(ENC2_RIGHT_A_PIN,  INPUT_PULLUP);
  pinMode(ENC2_RIGHT_B_PIN,  INPUT_PULLUP);
  pinMode(ENC3_CENTER_A_PIN, INPUT_PULLUP);
  pinMode(ENC3_CENTER_B_PIN, INPUT_PULLUP);
  pinMode(FAN_ENC_PIN,       INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1_LEFT_A_PIN),   onEnc1LeftISR,   RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2_RIGHT_A_PIN),  onEnc2RightISR,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC3_CENTER_A_PIN), onEnc3CenterISR, RISING);
  attachInterrupt(digitalPinToInterrupt(FAN_ENC_PIN),       onFanEncoderISR, RISING);

  dht.begin();

  // Non-blocking Wi-Fi Connection
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long wifi_start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - wifi_start) < 6000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    setupWebServer();
    Serial.print("Bot IP address (type this in the app): ");
    Serial.println(WiFi.localIP());
  }
}

// Asleep: everything stopped, only the Wi-Fi server runs so the app can wake the bot.
void sleepTick() {
  cmd_vlm = 0.0f;
  cmd_vrm = 0.0f;
  applyMotorSpeeds(0.0f, 0.0f);
  fan_pwm_duty    = 0;
  fan_speed_label = "OFF";
  active_nav_mode = "OFF";
  digitalWrite(L2_IN3_PIN, LOW);
  digitalWrite(L2_IN4_PIN, LOW);
  writePWM(L2_ENB_PIN, CH_FAN, 0);
  while (Serial1.available()) Serial1.read();   // discard PM2.5 data while asleep
  if (WiFi.status() == WL_CONNECTED) {
    server.handleClient();
  }
  delay(20);
}

void loop() {
  if (!bot_on) {
    sleepTick();
    return;
  }

  unsigned long now = millis();

  // Continuously parse incoming UART bytes from PM2.5 sensor (GPIO 17/18)
  readPM25UARTSensor();

  // 1. 40 ms Real-Time Navigation & Control Loop (Paper Sec 4.3: dt = 40 ms)
  if (now - last_control_ms >= CONTROL_DT_MS) {
    last_control_ms = now;

    readIRSensors();
    runAutonomousNavigation();
    applyMotorSpeeds(cmd_vlm, cmd_vrm);
    updateOdometry();
    updatePurifierFan();
  }

  // 2. 1000 ms Environmental Sensor & Fan RPM Update
  if (now - last_env_read_ms >= 1000) {
    last_env_read_ms = now;
    readEnvironmentalSensors();
  }

  // 3. 15000 ms ThingSpeak Cloud Telemetry Upload
  if (now - last_thingspeak_ms >= 15000) {
    last_thingspeak_ms = now;
    uploadToThingSpeak();
  }

  // 4. Serve Live Mobile App HTTP Requests
  if (WiFi.status() == WL_CONNECTED) {
    server.handleClient();
  }
}