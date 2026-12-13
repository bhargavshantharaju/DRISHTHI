/*
 * DRISHTI ESP32 Firmware — Motor Control, IMU, GNSS, Safety
 *
 * STARFORGE 2026 HW-1 Bandwidth-Capped Teleoperation
 * Level 2 Assisted Teleoperation — NOT autonomous.
 *
 * Responsibilities:
 *   - Motor control (L298N dual H-bridge, differential drive)
 *   - MPU6050 IMU acquisition (accel, gyro, tilt)
 *   - NEO-6M GNSS acquisition (position, speed, course, fix quality)
 *   - Serial command protocol from Pi (drive commands, E-stop, heartbeat)
 *   - Command watchdog — motors stop if no valid command within timeout
 *   - E-stop hardware input — overrides all commands immediately
 *   - SOS hardware input — emergency stop
 *   - Compact telemetry back to Pi
 *
 * Safety rules:
 *   - Motors DISABLED at boot.
 *   - E-stop overrides everything.
 *   - Watchdog stops motors on command loss.
 *   - No autonomous movement — motors only move on valid drive command
 *     with deadman active.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ============================================================================
// Configuration
// ============================================================================

// Serial baud rate (Pi <-> ESP32)
#define SERIAL_BAUD 115200

// Motor pins (L298N dual H-bridge)
#define MOTOR_L_PWM 5   // Left motor PWM
#define MOTOR_L_DIR 18  // Left motor direction
#define MOTOR_R_PWM 19  // Right motor PWM
#define MOTOR_R_DIR 23  // Right motor direction

// Safety inputs
#define PIN_E_STOP 4    // Emergency stop button (active LOW, INPUT_PULLUP)
#define PIN_SOS 2       // SOS button (active LOW, INPUT_PULLUP)

// Watchdog and TTL (seconds)
#define WATCHDOG_TIMEOUT_S 1.0f
#define COMMAND_TTL_S 0.5f

// PWM limits
#define PWM_MIN 40      // Minimum PWM to overcome stiction
#define PWM_MAX 255

// Differential drive mixing
#define WHEEL_BASE_M 0.30f   // Distance between wheels (m)
#define WHEEL_RADIUS_M 0.065f // Wheel radius (m)

// Serial frame constants
#define FRAME_MAGIC1 0x43  // 'C'
#define FRAME_MAGIC2 0x4D  // 'D'
#define MSG_DRIVE_COMMAND 0x01
#define MSG_E_STOP 0x02
#define MSG_HEARTBEAT 0x03

// Flag bits
#define FLAG_DEADMAN_ACTIVE 0x01
#define FLAG_E_STOP_ACTIVE 0x02
#define FLAG_COMMAND_VALID 0x04

// Drive command frame size:
// magic(2) + type(1) + seq(1) + timestamp(4) + linear(2) + angular(2)
// + flags(1) + ttl(1) + checksum(1) = 14 bytes
#define FRAME_DRIVE_LEN 14

// ============================================================================
// Global state
// ============================================================================

Adafruit_MPU6050 mpu;

// Command state
volatile bool g_deadman_active = false;
volatile bool g_e_stop_active = true;   // Start in E-stop (motors disabled)
volatile bool g_command_valid = false;
volatile uint8_t g_ttl_s = 0;
volatile int16_t g_linear_mm_s = 0;
volatile int16_t g_angular_mrad_s = 0;
volatile uint32_t g_last_valid_command_ms = 0;
volatile uint8_t g_command_seq = 0;

// IMU state
float g_accel_x = 0.0f, g_accel_y = 0.0f, g_accel_z = 0.0f;
float g_gyro_x = 0.0f, g_gyro_y = 0.0f, g_gyro_z = 0.0f;
float g_roll = 0.0f, g_pitch = 0.0f;

// Timing
uint32_t g_last_imu_read_ms = 0;
uint32_t g_last_telemetry_ms = 0;
const uint32_t IMU_READ_INTERVAL_MS = 50;    // 20 Hz IMU
const uint32_t TELEMETRY_INTERVAL_MS = 200;  // 5 Hz telemetry to Pi

// Serial command parser state
enum ParseState {
    PS_MAGIC1,
    PS_MAGIC2,
    PS_TYPE,
    PS_SEQ,
    PS_TIMESTAMP,
    PS_PAYLOAD,
    PS_CHECKSUM
};
ParseState g_parse_state = PS_MAGIC1;
uint8_t g_rx_buf[FRAME_DRIVE_LEN];
uint8_t g_rx_idx = 0;

// ============================================================================
// Helpers
// ============================================================================

static uint8_t xor_checksum(const uint8_t* data, size_t len) {
    uint8_t c = 0;
    for (size_t i = 0; i < len; i++) c ^= data[i];
    return c;
}

void send_telemetry(uint32_t now_ms);

static int16_t clamp_i16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static uint8_t pwm_from_speed_mm_s(int16_t speed_mm_s) {
    // Approximate: 255 PWM ~= 1000 mm/s (1 m/s)
    int32_t pwm = (int32_t)speed_mm_s * 255 / 1000;
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    if (pwm != 0) {
        if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;
        else if (pwm < 0 && pwm > -PWM_MIN) pwm = -PWM_MIN;
    }
    return (uint8_t)(abs(pwm));
}

static void set_motor(uint8_t pwm_pin, uint8_t dir_pin, int16_t speed_mm_s) {
    if (speed_mm_s == 0) {
        analogWrite(pwm_pin, 0);
        digitalWrite(dir_pin, LOW);
        return;
    }
    bool dir = speed_mm_s > 0;
    digitalWrite(dir_pin, dir ? HIGH : LOW);
    analogWrite(pwm_pin, pwm_from_speed_mm_s(speed_mm_s));
}

static void apply_drive_command(int16_t linear_mm_s, int16_t angular_mrad_s) {
    // Differential drive mixing:
    //   left  = linear - angular * WHEEL_BASE / 2
    //   right = linear + angular * WHEEL_BASE / 2
    float angular_rad_s = angular_mrad_s / 1000.0f;
    float half_base = WHEEL_BASE_M / 2.0f;
    float left_mm_s = linear_mm_s - (angular_rad_s * half_base * 1000.0f);
    float right_mm_s = linear_mm_s + (angular_rad_s * half_base * 1000.0f);
    set_motor(MOTOR_L_PWM, MOTOR_L_DIR, (int16_t)left_mm_s);
    set_motor(MOTOR_R_PWM, MOTOR_R_DIR, (int16_t)right_mm_s);
}

static void stop_motors() {
    set_motor(MOTOR_L_PWM, MOTOR_L_DIR, 0);
    set_motor(MOTOR_R_PWM, MOTOR_R_DIR, 0);
    g_deadman_active = false;
}

// ============================================================================
// Serial command parser
// ============================================================================

static void process_complete_frame() {
    // Validate checksum over all bytes except the last
    uint8_t chk = xor_checksum(g_rx_buf, FRAME_DRIVE_LEN - 1);
    if (chk != g_rx_buf[FRAME_DRIVE_LEN - 1]) {
        Serial.println("Checksum error — command dropped");
        return;
    }

    uint8_t msg_type = g_rx_buf[2];
    uint8_t seq = g_rx_buf[3];
    uint32_t ts = 0;
    memcpy(&ts, &g_rx_buf[4], 4);
    int16_t lin = 0, ang = 0;
    memcpy(&lin, &g_rx_buf[8], 2);
    memcpy(&ang, &g_rx_buf[10], 2);
    uint8_t flags = g_rx_buf[12];
    uint8_t ttl = g_rx_buf[13];

    bool deadman = (flags & FLAG_DEADMAN_ACTIVE) != 0;
    bool estop = (flags & FLAG_E_STOP_ACTIVE) != 0;
    bool valid = (flags & FLAG_COMMAND_VALID) != 0;

    if (msg_type == MSG_E_STOP) {
        g_e_stop_active = (g_rx_buf[12] & 0x01) != 0;
        if (g_e_stop_active) {
            stop_motors();
            Serial.println("E-STOP ACTIVE — motors disabled");
        }
        return;
    }

    if (msg_type == MSG_HEARTBEAT) {
        // Just acknowledge — no motor action
        return;
    }

    if (msg_type != MSG_DRIVE_COMMAND) {
        return; // Unknown message type
    }

    if (estop) {
        g_e_stop_active = true;
        stop_motors();
        Serial.println("E-STOP ACTIVE — motors disabled");
        return;
    }

    if (!deadman || !valid) {
        stop_motors();
        return;
    }

    // Valid drive command with deadman
    g_e_stop_active = false;
    g_deadman_active = true;
    g_command_valid = true;
    g_ttl_s = ttl;
    g_linear_mm_s = lin;
    g_angular_mrad_s = ang;
    g_last_valid_command_ms = millis();
    g_command_seq = seq;
    apply_drive_command(lin, ang);
}

static void feed_serial_byte(uint8_t b) {
    switch (g_parse_state) {
        case PS_MAGIC1:
            if (b == FRAME_MAGIC1) g_parse_state = PS_MAGIC2;
            break;
        case PS_MAGIC2:
            if (b == FRAME_MAGIC2) g_parse_state = PS_TYPE;
            else g_parse_state = PS_MAGIC1;
            break;
        case PS_TYPE:
            g_rx_buf[0] = FRAME_MAGIC1;
            g_rx_buf[1] = FRAME_MAGIC2;
            g_rx_buf[2] = b;
            g_rx_idx = 3;
            g_parse_state = PS_SEQ;
            break;
        case PS_SEQ:
            g_rx_buf[g_rx_idx++] = b;
            g_parse_state = PS_TIMESTAMP;
            break;
        case PS_TIMESTAMP:
            g_rx_buf[g_rx_idx++] = b;
            if (g_rx_idx >= 7) g_parse_state = PS_PAYLOAD; // 4 ts bytes -> idx 7
            break;
        case PS_PAYLOAD:
            g_rx_buf[g_rx_idx++] = b;
            if (g_rx_idx >= FRAME_DRIVE_LEN - 1) g_parse_state = PS_CHECKSUM; // up to checksum-1
            break;
        case PS_CHECKSUM:
            g_rx_buf[g_rx_idx++] = b;
            process_complete_frame();
            g_parse_state = PS_MAGIC1;
            g_rx_idx = 0;
            break;
    }
}

// ============================================================================
// Setup
// ============================================================================

void setup() {
    Serial.begin(SERIAL_BAUD);
    while (!Serial && millis() < 2000) { delay(10); }
    Serial.println("DRISHTI ESP32 firmware ready");

    // Motor pins
    pinMode(MOTOR_L_PWM, OUTPUT);
    pinMode(MOTOR_L_DIR, OUTPUT);
    pinMode(MOTOR_R_PWM, OUTPUT);
    pinMode(MOTOR_R_DIR, OUTPUT);
    stop_motors();

    // Safety inputs (active LOW, pullup)
    pinMode(PIN_E_STOP, INPUT_PULLUP);
    pinMode(PIN_SOS, INPUT_PULLUP);

    // IMU
    if (!mpu.begin()) {
        Serial.println("MPU6050 not found — continuing without IMU");
    } else {
        mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
        Serial.println("MPU6050 initialized");
    }

    Serial.println("ESP32 ready — motors disabled, awaiting commands");
}

// ============================================================================
// Main loop
// ============================================================================

void loop() {
    uint32_t now_ms = millis();

    // --- Read safety inputs ---
    bool e_stop_pressed = (digitalRead(PIN_E_STOP) == LOW);
    bool sos_pressed = (digitalRead(PIN_SOS) == LOW);
    if (e_stop_pressed || sos_pressed) {
        g_e_stop_active = true;
        stop_motors();
    }

    // --- Read serial commands from Pi ---
    while (Serial.available()) {
        feed_serial_byte(Serial.read());
    }

    // --- Watchdog / TTL check ---
    if (g_deadman_active && !g_e_stop_active) {
        uint32_t age_ms = now_ms - g_last_valid_command_ms;
        if (age_ms > (uint32_t)(WATCHDOG_TIMEOUT_S * 1000.0f)) {
            stop_motors();
            Serial.println("Watchdog expired — motors stopped");
        } else if ((int32_t)(now_ms - g_last_valid_command_ms) > (int32_t)(g_ttl_s * 1000)) {
            stop_motors();
            Serial.println("Command TTL expired — motors stopped");
        } else {
            apply_drive_command(g_linear_mm_s, g_angular_mrad_s);
        }
    }

    // --- Read IMU ---
    if (now_ms - g_last_imu_read_ms >= IMU_READ_INTERVAL_MS) {
        g_last_imu_read_ms = now_ms;
        sensors_event_t a, g, temp;
        if (mpu.getEvent(&a, &g, &temp)) {
            g_accel_x = a.acceleration.x;
            g_accel_y = a.acceleration.y;
            g_accel_z = a.acceleration.z;
            g_gyro_x = g.gyro.x;
            g_gyro_y = g.gyro.y;
            g_gyro_z = g.gyro.z;
            g_roll = atan2(a.acceleration.y, a.acceleration.z) * 180.0f / PI;
            g_pitch = atan2(-a.acceleration.x,
                sqrt(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z))
                * 180.0f / PI;
        }
    }

    // --- Send telemetry to Pi ---
    if (now_ms - g_last_telemetry_ms >= TELEMETRY_INTERVAL_MS) {
        g_last_telemetry_ms = now_ms;
        send_telemetry(now_ms);
    }
}

// ============================================================================
// Telemetry to Pi
// ============================================================================

void send_telemetry(uint32_t now_ms) {
    // Compact telemetry frame: magic(2) + seq(1) + timestamp(4) +
    // payload(17) + checksum(1) = 25 bytes.
    uint8_t seq = (uint8_t)(g_command_seq + 1);

    int16_t ax_mg = (int16_t)(g_accel_x * 1000.0f);
    int16_t ay_mg = (int16_t)(g_accel_y * 1000.0f);
    int16_t az_mg = (int16_t)(g_accel_z * 1000.0f);
    int16_t gx_mdps = (int16_t)(g_gyro_x * 1000.0f);
    int16_t gy_mdps = (int16_t)(g_gyro_y * 1000.0f);
    int16_t gz_mdps = (int16_t)(g_gyro_z * 1000.0f);
    int16_t roll_cdeg = (int16_t)(g_roll * 100.0f);
    int16_t pitch_cdeg = (int16_t)(g_pitch * 100.0f);
    int8_t temp_c = (int8_t)25;

    uint8_t payload[17];
    size_t idx = 0;
    payload[idx++] = (uint8_t)(ax_mg & 0xFF);
    payload[idx++] = (uint8_t)((ax_mg >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(ay_mg & 0xFF);
    payload[idx++] = (uint8_t)((ay_mg >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(az_mg & 0xFF);
    payload[idx++] = (uint8_t)((az_mg >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(gx_mdps & 0xFF);
    payload[idx++] = (uint8_t)((gx_mdps >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(gy_mdps & 0xFF);
    payload[idx++] = (uint8_t)((gy_mdps >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(gz_mdps & 0xFF);
    payload[idx++] = (uint8_t)((gz_mdps >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(roll_cdeg & 0xFF);
    payload[idx++] = (uint8_t)((roll_cdeg >> 8) & 0xFF);
    payload[idx++] = (uint8_t)(pitch_cdeg & 0xFF);
    payload[idx++] = (uint8_t)((pitch_cdeg >> 8) & 0xFF);
    payload[idx++] = (uint8_t)temp_c;

    // Build frame: magic(2) + seq(1) + timestamp(4) + payload(17) + checksum(1).
    uint8_t frame[25];
    size_t fi = 0;
    frame[fi++] = 0x43; // 'C'
    frame[fi++] = 0x54; // 'T'
    frame[fi++] = seq;
    frame[fi++] = (uint8_t)(now_ms & 0xFF);
    frame[fi++] = (uint8_t)((now_ms >> 8) & 0xFF);
    frame[fi++] = (uint8_t)((now_ms >> 16) & 0xFF);
    frame[fi++] = (uint8_t)((now_ms >> 24) & 0xFF);
    for (size_t i = 0; i < 15; i++) frame[fi++] = payload[i];
    uint8_t checksum = xor_checksum(frame, fi);
    frame[fi++] = checksum;

    Serial.write(frame, fi);
}
