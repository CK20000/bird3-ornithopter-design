// SPDX-License-Identifier: Apache-2.0
// bird3 flight controller. Hardware-independent part, also built into the SIL tests.
// Board facts (IMU mounting, dividers, addresses) come from board.h.
#ifndef BIRD3_H
#define BIRD3_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "board.h"

#ifdef __cplusplus
extern "C" {
#endif

#define B3_G 9.80665f
#define B3_PI 3.14159265358979323846f
// bird3 A3, iteration 5 (421 g). SI unless stated; the host tests compare
// these constants against the simulator model before running any flights.
#define B3_MASS_KG 0.421627
#define B3_CG_X_MM 57.379170f
#define B3_CG_Y_MM 22.872614f
#define B3_CG_Z_MM 5.868984f
#define B3_TRIM_HZ 6.5650000f
#define B3_PITCH_TRIM 0.062657320147f
#define B3_ELEVATOR_TRIM (0.165282680164f)
#define B3_DESIGN_MPS 9.5f
#define B3_MAX_HZ 10.5f
#define B3_MIN_RUN_HZ 4.0f
#define B3_BEAT_SLEW 6.0f   // Hz/s, not surface travel
#define B3_SERVO_SLEW 4.1f  // rad/s at the elevon
#define B3_THROW 0.52f

// Hacker A10-9L. Back-EMF uses motor speed (crank speed times reduction).
// Gear losses affect shaft torque, not the motor voltage constant.
#define B3_MOTOR_KE 0.005617   // V s/rad, also N m/A
#define B3_GEAR_RATIO 20.1167
#define B3_MOTOR_OHM 0.21f
#define B3_MOTOR_IDLE_A 0.72f
#define B3_MOTOR_LIMIT_A 7.5f  // model limit, NOT a measured current
#define B3_NOLOAD_CAP_HZ 10.0f
#define B3_V_PER_HZ (2.0f * B3_PI * (float)B3_MOTOR_KE * (float)B3_GEAR_RATIO)
#define B3_MIN_PWM 1000u
#define B3_RC_TIMEOUT 100u
#define B3_BARO_TIMEOUT 180u
#define B3_NAV_TIMEOUT 2200u

// One list for default values, USB parameter names, bounds and both flash slots.
// Changing this list requires incrementing LIST_VERSION in storage.c. The IMU
// defaults are facts of the board (board.h): saved settings are tied to them there.
#define B3_SETTINGS(X) \
    X(left_us,      1500, 1400, 1600) \
    X(right_us,     1500, 1400, 1600) \
    X(left_span,     400,  100,  500) \
    X(right_span,    400,  100,  500) \
    X(left_reverse,    0,    0,    1) \
    X(right_reverse,   1,    0,    1) \
    X(imu1_quarters, B3_IMU1_QUARTERS, 0, 3) \
    X(imu2_quarters, B3_IMU2_QUARTERS, 0, 3) \
    X(imu1_x_um,    B3_IMU1_X_UM, -8000, 8000) \
    X(imu1_y_um,    B3_IMU1_Y_UM, -8000, 8000) \
    X(imu1_z_um,    B3_IMU1_Z_UM, -4000, 4000) \
    X(imu2_x_um,    B3_IMU2_X_UM, -8000, 8000) \
    X(imu2_y_um,    B3_IMU2_Y_UM, -8000, 8000) \
    X(imu2_z_um,    B3_IMU2_Z_UM, -4000, 4000) \
    X(vbat_permille,1000,  900, 1100) \
    X(bec_permille, 1000,  900, 1100) \
    X(esc_max_us,   1750, 1100, 1800) \
    X(load_mv,       550,    0, 1200) \
    X(pitch_pct,     110,   40,  150) \
    X(roll_pct,      135,   40,  150) \
    X(height_pct,     80,   40,  150) \
    X(trim_mrad,       0,  -75,   75) \
    X(gps_assist,      0,    0,    0) \
    X(qmc5883l,        0,    0,    1)

typedef struct {
#define B3_FIELD(key, value, minval, maxval) int32_t key;
    B3_SETTINGS(B3_FIELD)
#undef B3_FIELD
} Config;

void config_defaults(Config *c);
bool config_valid(const Config *c);
bool config_set(Config *c, const char *name, int32_t value);

typedef struct { float x, y, z; } V3;
typedef struct { float w, x, y, z; } Quat;
// Chip axes as read from each sensor, SI units. imuN_quarters turns them into board
// axes (forward, left, up); a level, stationary board then reads +g on z.
typedef struct { V3 accel, gyro; bool fresh; uint32_t sample_us; bool timed; } Imu;
typedef struct {
    Imu imu[2];
    float battery_v, rail_v, pressure_pa;
    bool new_pressure, permit, timing_error;
} Inputs;

typedef enum { MANUAL = 0, STABILIZE = 1, ALTITUDE = 2 } Mode;
typedef enum { CALIBRATING, DISARMED, ARMED, FAILSAFE } ArmState;
enum {
    BAD_RC     = 1u << 0, BAD_IMU   = 1u << 1, IMU_MISMATCH = 1u << 2,
    BAD_BAT    = 1u << 3, BAD_RAIL  = 1u << 4, OVERRUN      = 1u << 5,
    LOCKED     = 1u << 6, DEGRADED  = 1u << 7, NO_HEIGHT    = 1u << 8,
    LOW_BAT    = 1u << 9, NO_FIX    = 1u << 10, BAD_MATH   = 1u << 11,
    FAST_BEAT  = 1u << 12
};

typedef struct {
    uint8_t packet[64], used, quality;
    uint16_t ch[16];
    uint32_t last_byte_ms, last_rc_ms, last_lq_ms;
    bool valid, seen_lq;
} Radio;

typedef struct {
    int32_t lat_e7, lon_e7;
    float speed_ms, course_deg, altitude_m;
    uint32_t fix_ms, sentence_ms, height_ms;
    uint8_t sats;
    bool fix, has_height, receiving;
} Nav;

typedef struct {
    uint8_t data[104];
    uint16_t used;
    uint32_t last_ms;
} GpsParser;

typedef struct {
    uint16_t esc_us, left_us, right_us;
    float hz, left_rad, right_rad;
} Outputs;

typedef struct {
    V3 acc, gyro, previous, alpha, bias;
    V3 prior_w, prior_a;
    uint32_t sample_us, interval_us;
    V3 sum_g, sum_a;
    float sum_g2, sum_a2;
    uint16_t age, count;
    bool usable;
} ImuState;

typedef struct {
    float p0, stage, height, climb;
    float raw_height, previous_pa, inertial_dv, checkpoint_height, checkpoint_climb;
    uint32_t check_ms;
    unsigned unchanged, inconsistent;
    uint32_t last_ms;
    unsigned samples;
    bool fresh;
} Baro;

typedef struct { float x1, x2, y1, y2; } Notch;
typedef struct {
    float filtered, hz;
    bool negative;
    uint8_t fast_cycles;
    uint32_t last_ms;
    Notch pitch, roll;
} Wingbeat;

typedef struct {
    Config cfg;
    Radio rc;
    Nav nav;
    ArmState state;
    Mode mode;
    uint16_t flags, trip;
    uint32_t now, prev_ms, armed_ms;
    bool started, phase, calibrated, arm_ready, hold_blocked, climbing;
    uint16_t still_ms, ready_ms, mismatch_ms, rail_bad_ms, bat_bad_ms;
    ImuState imu[2];
    Quat q;
    V3 rate, acc, mean_acc, last_rate, last_acc, rate_residual, disputed_angle;
    bool running, limited, takeover, beat_warning;
    uint32_t release_ms;
    float requested_hz, achievable_hz;
    float pitch, roll, yaw, pitch_rate, roll_rate, pitch_filtered, roll_filtered;
    float pitch_ref, roll_ref, pitch_i, roll_i, speed_trim;
    Baro baro;
    float height_ref, height_i, climb_ref;
    float battery_v, rail_v;
    Wingbeat beat;
    Outputs out;
} Flight;

void flight_init(Flight *f, const Config *config);
// Call every millisecond. The clock is monotonic modulo 2^32. Only actual samples are fresh.
void flight_tick(Flight *f, const Inputs *in, uint32_t ms);
V3 remove_lever(V3 accel, V3 rate, V3 alpha, V3 offset_m);
uint16_t servo_pulse(const Config *c, unsigned side, float deflection);
uint8_t crsf_crc(const uint8_t *p, size_t length);
void crsf_byte(Radio *rc, uint8_t b, uint32_t ms);
size_t crsf_telemetry(const Flight *f, unsigned slot, uint8_t output[32]);
void gps_byte(GpsParser *p, Nav *n, uint8_t b, uint32_t ms);
// DPS310, using 4x pressure and 2x temperature, without shift.
typedef struct { int32_t c0,c1,c00,c10,c01,c11,c20,c21,c30; } DpsCal;
bool dps_decode(DpsCal *cal, const uint8_t coeff[18]);
float dps_pressure(const DpsCal *cal, const uint8_t raw[6]);

#ifdef __cplusplus
}
#endif
#endif
