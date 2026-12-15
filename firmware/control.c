// SPDX-License-Identifier: Apache-2.0
// All dynamics use the simulator's forward/left/up frame and SI units.
#include "bird3.h"
#include <math.h>
#include <string.h>

#define CTRL_DT 0.002f
#define STILL_SAMPLES 1500u

void config_defaults(Config *c) {
#define SET_DEFAULT(key, value, lo, hi) c->key = value;
    B3_SETTINGS(SET_DEFAULT)
#undef SET_DEFAULT
}

bool config_valid(const Config *c) {
#define BOUNDS(key, value, lo, hi) if (c->key < (lo) || c->key > (hi)) return false;
    B3_SETTINGS(BOUNDS)
#undef BOUNDS
    return c->left_us - c->left_span >= 1000 && c->left_us + c->left_span <= 2000 &&
           c->right_us - c->right_span >= 1000 && c->right_us + c->right_span <= 2000 &&
           // both IMUs inside the 16 mm circle of the specification (micrometres)
           c->imu1_x_um*c->imu1_x_um + c->imu1_y_um*c->imu1_y_um <= 64000000 &&
           c->imu2_x_um*c->imu2_x_um + c->imu2_y_um*c->imu2_y_um <= 64000000;
}

bool config_set(Config *c, const char *name, int32_t value) {
    Config candidate = *c;
#define ASSIGN(key, initial, lo, hi) if (!strcmp(name, #key)) candidate.key = value; else
    B3_SETTINGS(ASSIGN) return false;
#undef ASSIGN
    if (!config_valid(&candidate)) return false;
    *c = candidate;
    return true;
}

static float clamp(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static float slew(float prev, float target, float max_step) {
    return prev + clamp(target - prev, -max_step, max_step);
}

static float lowpass(float y, float x, float tau, float dt) {
    return y + dt / (dt + tau) * (x - y);
}

static V3 add(V3 a, V3 b) { return (V3){a.x + b.x, a.y + b.y, a.z + b.z}; }
static V3 sub(V3 a, V3 b) { return (V3){a.x - b.x, a.y - b.y, a.z - b.z}; }
static V3 mul(V3 v, float s) { return (V3){s*v.x, s*v.y, s*v.z}; }
static float mag2(V3 a) { return a.x*a.x + a.y*a.y + a.z*a.z; }
static V3 cross(V3 a, V3 b) {
    return (V3){a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

static V3 rotate(V3 a, int quarters) {
    switch (quarters) {
    case 1: return (V3){-a.y, a.x, a.z};
    case 2: return (V3){-a.x, -a.y, a.z};
    case 3: return (V3){a.y, -a.x, a.z};
    default: return a;
    }
}

V3 remove_lever(V3 accel, V3 rate, V3 alpha, V3 offset_m) {
    return sub(sub(accel, cross(alpha, offset_m)), cross(rate, cross(rate, offset_m)));
}

// CG of the five links at rest in the simulator body frame (symmetry plane
// y = 23 mm). From CG to board mid-plane, then to each layout-B proof mass.
static V3 imu_lever(const Config *c, unsigned i) {
    V3 centre = {128.0f - B3_CG_X_MM, 23.0f - B3_CG_Y_MM, -8.2f - B3_CG_Z_MM};
    V3 place = i ? (V3){c->imu2_x_um, c->imu2_y_um, c->imu2_z_um} :
                   (V3){c->imu1_x_um, c->imu1_y_um, c->imu1_z_um};
    return add(mul(centre, 0.001f), mul(place, 0.000001f));
}

static bool in_range(V3 v, float limit) {
    return fabsf(v.x) < limit && fabsf(v.y) < limit && fabsf(v.z) < limit;
}

static void update_unit(Flight *f, unsigned i, const Imu *s) {
    ImuState *u = &f->imu[i];
    if (u->age < 1000) ++u->age;
    if (s->fresh && in_range(s->accel, 15.98f*B3_G) && in_range(s->gyro, 34.85f)) {
        const int angle = i ? f->cfg.imu2_quarters : f->cfg.imu1_quarters;
        V3 a = rotate(s->accel, angle);
        V3 w = sub(rotate(s->gyro, angle), u->bias);
        uint32_t stamp = s->timed ? s->sample_us : f->now*1000u;
        uint32_t span = stamp - u->sample_us;
        if (u->usable && (span < 200u || span > 4200u)) {
            if (u->age >= 4) u->usable = false;
            return;
        }
        u->prior_w = u->gyro;
        u->prior_a = u->acc;
        u->interval_us = u->usable ? span : 0;
        u->sample_us = stamp;
        if (u->usable && f->calibrated) {
            // Differentiate the bias-corrected gyro, low-pass the derivative at ~25 Hz.
            V3 derivative = mul(sub(w, u->previous), 1000000.0f / span);
            u->alpha = add(u->alpha, mul(sub(derivative, u->alpha), span/(6000.0f + span)));
        } else {
            u->alpha = (V3){0};
        }
        u->gyro = u->previous = w;
        u->acc = f->calibrated ? remove_lever(a, w, u->alpha, imu_lever(&f->cfg, i)) : a;
        u->age = 0;
        u->usable = true;
    }
    if (u->age >= 4) u->usable = false;
}

static void reset_still(Flight *f) {
    f->still_ms = 0;
    for (int i = 0; i < 2; ++i) {
        ImuState *u = &f->imu[i];
        u->sum_g = u->sum_a = (V3){0};
        u->sum_g2 = u->sum_a2 = 0;
        u->count = 0;
    }
}

static void calibrate(Flight *f) {
    for (int i = 0; i < 2; ++i) {
        ImuState *u = &f->imu[i];
        float a2 = mag2(u->acc);
        if (!u->usable || mag2(u->gyro) > 0.01f || a2 < 85 || a2 > 109 || u->acc.z < 8.3f || u->acc.x*u->acc.x + u->acc.y*u->acc.y > 21.0f) {
            reset_still(f);
            return;
        }
        if (!u->age) {
            u->sum_g = add(u->sum_g, u->gyro);
            u->sum_a = add(u->sum_a, u->acc);
            u->sum_g2 += mag2(u->gyro);
            u->sum_a2 += a2;
            ++u->count;
        }
    }
    if (++f->still_ms < STILL_SAMPLES) return;
    V3 bias[2], acc[2];
    for (int i = 0; i < 2; ++i) {
        const ImuState *u = &f->imu[i];
        if (u->count < STILL_SAMPLES * 8 / 10) {
            reset_still(f);
            return;
        }
        float scale = 1.0f / u->count;
        bias[i] = mul(u->sum_g, scale);
        acc[i] = mul(u->sum_a, scale);
        if (u->sum_g2 * scale - mag2(bias[i]) > 0.00012f ||
            u->sum_a2 * scale - mag2(acc[i]) > 0.15f) {
            reset_still(f);
            return;
        }
    }
    if (mag2(sub(acc[0], acc[1])) > 1.0f) {
        reset_still(f);
        return;
    }
    for (int i = 0; i < 2; ++i) {
        f->imu[i].bias = bias[i];
        f->imu[i].previous = f->imu[i].gyro = (V3){0};
    }
    V3 up = mul(add(acc[0], acc[1]), 0.5f);
    // Rotation carrying the initial measured vertical into world +Z (yaw is relative).
    f->mean_acc = up;
    up = mul(up, 1.0f/sqrtf(mag2(up)));
    float d = sqrtf(2.0f*(1 + up.z));
    f->q = (Quat){0.5f*d, up.y/d, -up.x/d, 0};
    f->pitch_filtered = asinf(clamp(up.x, -1, 1));
    f->roll_filtered = atan2f(up.y, up.z);
    f->last_rate = f->rate_residual = f->disputed_angle = (V3){0};
    f->mismatch_ms = 0;
    f->calibrated = true;
    f->state = DISARMED;
}

// Interpolate the newer observation back to the earlier sample. Never extrapolate.
// DRDY is a conversion timestamp, not a measurement of the internal group delay.
static bool at_epoch(const ImuState *unit, uint32_t epoch, V3 *w, V3 *a) {
    uint32_t dt = unit->sample_us - epoch;
    if (dt > unit->interval_us || dt > 1500u) return false;
    float fraction = dt ? (float)dt / unit->interval_us : 0.0f;
    *w = add(unit->gyro, mul(sub(unit->prior_w,unit->gyro),fraction));
    *a = add(unit->acc, mul(sub(unit->prior_a,unit->acc),fraction));
    return true;
}

static void forget_attitude(Flight *f) {
    f->calibrated = false;
    f->arm_ready = false;
    f->ready_ms = 0;
    f->rate = f->last_rate = f->rate_residual = f->disputed_angle = (V3){0};
    for (unsigned i = 0; i < 2; ++i) f->imu[i] = (ImuState){0};
    reset_still(f);
}

static uint16_t sense(Flight *f, const Inputs *in) {
    update_unit(f, 0, &in->imu[0]);
    update_unit(f, 1, &in->imu[1]);
    if (!f->calibrated && f->state != ARMED) calibrate(f);
    const ImuState *a = &f->imu[0], *b = &f->imu[1];
    if (!a->usable && !b->usable) {
        if (f->calibrated) forget_attitude(f);
        return BAD_IMU;
    }
    if (a->usable && b->usable) {
        uint32_t epoch = (int32_t)(a->sample_us - b->sample_us) < 0 ? a->sample_us : b->sample_us;
        V3 wa, wb, aa, ab;
        bool aligned = at_epoch(a,epoch,&wa,&aa) && at_epoch(b,epoch,&wb,&ab);
        if (!aligned) {
            if (f->mismatch_ms < 100) ++f->mismatch_ms;
            if (f->mismatch_ms >= 4) {
                forget_attitude(f);
                return IMU_MISMATCH;
            }
            return DEGRADED;
        }
        V3 delta = sub(wa,wb);
        if (f->calibrated) {
            f->rate_residual = add(f->rate_residual,mul(sub(delta,f->rate_residual),0.02f));
            // Bound signed angle error, not just the number of consecutive bad samples.
            f->disputed_angle = add(mul(f->disputed_angle,0.999f),mul(delta,0.0005f));
            bool spike = mag2(delta) > 0.36f;
            bool mismatch = spike || mag2(sub(aa,ab)) > 100.0f;
            if (mismatch && f->mismatch_ms < 100) ++f->mismatch_ms;
            if (!mismatch && f->mismatch_ms) --f->mismatch_ms;
            if (mag2(delta) > 16 || mag2(f->rate_residual) > 0.0144f ||
                mag2(f->disputed_angle) > 0.000625f || f->mismatch_ms >= 35) {
                forget_attitude(f);
                return IMU_MISMATCH;
            }
            if (mismatch) return DEGRADED; // never integrate a disputed spike
        }
        f->rate = mul(add(wa,wb),0.5f);
        f->acc = mul(add(aa,ab),0.5f);
        return 0;
    }
    const ImuState *u = a->usable ? a : b;
    f->rate = u->gyro;
    f->acc = u->acc;
    return DEGRADED;
}

static V3 vertical(Quat q) {
    return (V3){2*(q.x*q.z - q.w*q.y), 2*(q.y*q.z + q.w*q.x), 1 - 2*(q.x*q.x + q.y*q.y)};
}

static bool orientation(Flight *f, V3 gyro) {
    Quat q = f->q;
    // The tilt reference is averaged across strokes. Do not correct towards the
    // launch impulse, force peaks, or near-zero specific force in a ballistic arc.
    V3 specific = f->acc;
    // Subtract the lateral component of a coordinated turn at design speed.
    // Do not mistake sustained centripetal force for bank towards the horizon.
    if (f->state == ARMED && f->out.hz >= B3_MIN_RUN_HZ) specific.y -= B3_DESIGN_MPS*gyro.z;
    f->mean_acc = add(f->mean_acc, mul(sub(specific, f->mean_acc), CTRL_DT/0.24f));
    float len = sqrtf(mag2(f->mean_acc));
    bool flying = f->state == ARMED;
    if (len > 8.2f && len < 11.4f && (!flying || (f->running && f->now - f->release_ms > 1800))) {
        V3 correction = cross(mul(f->mean_acc, 1.0f/len), vertical(q));
        if (!flying || mag2(correction) < 0.10f)
            gyro = add(gyro, mul(correction, flying ? 0.25f : 2.0f));
    }
    V3 d = mul(gyro, 0.5f * CTRL_DT);
    Quat next = {q.w - q.x*d.x - q.y*d.y - q.z*d.z,
                 q.x + q.w*d.x + q.y*d.z - q.z*d.y,
                 q.y + q.w*d.y + q.z*d.x - q.x*d.z,
                 q.z + q.w*d.z + q.x*d.y - q.y*d.x};
    float norm = next.w*next.w + next.x*next.x + next.y*next.y + next.z*next.z;
    if (!(norm > 0.5f && norm < 1.5f)) return false;
    float k = 1.0f / sqrtf(norm);
    f->q = q = (Quat){next.w*k, next.x*k, next.y*k, next.z*k};
    V3 up = vertical(q);
    f->pitch = asinf(clamp(up.x, -1, 1));
    f->roll = atan2f(up.y, up.z);
    f->yaw = atan2f(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
    return isfinite(f->pitch) && isfinite(f->roll) && isfinite(f->yaw);
}

static void barometer(Flight *f, const Inputs *in) {
    Baro *h = &f->baro;
    const float p = in->pressure_pa;
    uint32_t gap = f->now - h->last_ms;
    if (gap > B3_BARO_TIMEOUT) h->fresh = false;
    if (h->samples && f->calibrated) {
        V3 up = vertical(f->q);
        float dv = f->acc.x*up.x + f->acc.y*up.y + f->acc.z*up.z - B3_G;
        h->inertial_dv += 0.001f * clamp(dv,-30,30);
    }
    if (!in->new_pressure || !(p > 30000 && p < 120000)) return;
    // A timed-out but still frozen pressure stream cannot start another acquisition.
    if (h->unchanged >= 48 && p == h->previous_pa) {
        h->fresh = false;
        return;
    }
    if (!h->samples || gap > B3_BARO_TIMEOUT) {
        // Pressure at the launch site, NOT terrain clearance. Capture a new datum
        // on start/reacquisition only, never while a hold is active.
        *h = (Baro){.p0 = p, .previous_pa = p, .check_ms = f->now,
                    .last_ms = f->now, .samples = 1};
        return;
    }
    if (gap < 10) return;
    float dt = 0.001f * gap;
    float z = 44330.0f * (1.0f - powf(p / h->p0, 0.190295f));
    if (p == h->previous_pa) {
        if (h->unchanged < 1000) ++h->unchanged;
    } else h->unchanged = 0;
    h->previous_pa = p;
    // Allow the characterized synthetic beat ripple separately from plausible motion.
    // No barometric-only gate can distinguish all slow port bias from true climb.
    float residual = z - h->raw_height - h->climb*dt;
    if (h->unchanged >= 48 || fabsf(residual) > 1.20f + 5.0f*dt ||
        fabsf(z-h->height) > 2.3f + 4.0f*dt) {
        h->fresh = false;
        h->samples = 0;
        return;
    }
    h->raw_height = z;
    if (f->now - h->check_ms >= 500u) {
        float span = (f->now - h->check_ms)*0.001f;
        float predicted = h->checkpoint_height + span*(h->checkpoint_climb + 0.5f*h->inertial_dv);
        bool suspect = fabsf(h->height - predicted) > 0.80f;
        h->inconsistent = suspect ? h->inconsistent + 1 : 0;
        h->checkpoint_height = h->height;
        h->checkpoint_climb = h->climb;
        h->check_ms = f->now;
        h->inertial_dv = 0;
        if (h->inconsistent >= 2) {
            h->fresh = false;
            h->samples = 0;
            return;
        }
    }
    // Two real poles below the slowest wingbeat. Differentiating *after* filtering
    // keeps the 32 Hz sampler's pressure pulses out of the climb feedback.
    h->stage = lowpass(h->stage, z, 0.10f, dt);
    float last = h->height;
    h->height = lowpass(last, h->stage, 0.10f, dt);
    h->climb = lowpass(h->climb, (h->height - last) / dt, 0.15f, dt);
    h->last_ms = f->now;
    if (h->samples < 32) ++h->samples;
    h->fresh = h->samples >= 24;
}

// Hysteretic cycle detector on vertical specific force. This is NOT a tachometer.
// Advisory only. A second harmonic cannot safely be used as a tachometer.
static void measure_beat(Flight *f) {
    Wingbeat *b = &f->beat;
    if (f->out.hz < 3.5f) {
        *b = (Wingbeat){0};
        f->beat_warning = false;
        return;
    }
    b->filtered = lowpass(b->filtered, f->acc.z - f->mean_acc.z, 0.016f, CTRL_DT);
    uint32_t period = f->now - b->last_ms;
    if (period > 360) {
        b->hz = 0;
        b->fast_cycles = 0;
    }
    if (b->filtered < -1.2f) b->negative = true;
    if (b->negative && b->filtered > 1.2f && period >= 75) {
        b->negative = false;
        b->last_ms = f->now;
        float hz = 1000.0f/period;
        // Reject harmonics and subharmonics instead of publishing a held speed.
        if (hz > B3_MAX_HZ) {
            if (b->fast_cycles < 255) ++b->fast_cycles;
            if (b->fast_cycles >= 4) f->beat_warning = true;
        } else b->fast_cycles = 0;
        if (hz >= 3.0f && hz <= B3_MAX_HZ && fabsf(hz - f->out.hz) < 1.25f)
            b->hz = b->hz > 0 ? b->hz + 0.35f*(hz - b->hz) : hz;
        else b->hz = 0;
    }
}

static float notch(Notch *s, float x, float hz) {
    if (hz < 3.0f) return x;
    float w = 2*B3_PI*CTRL_DT*hz;
    float a = sinf(w)/5.0f;   // Q=2.5
    float y = (x + s->x2 - 2*cosf(w)*(s->x1 - s->y1) - (1 - a)*s->y2) / (1 + a);
    s->x2 = s->x1;
    s->x1 = x;
    s->y2 = s->y1;
    s->y1 = y;
    return y;
}

static void measurements(Flight *f, V3 rate) {
    measure_beat(f);
    float hz = f->beat.hz > 0 ? f->beat.hz : f->out.hz;
    float pitch_rate = notch(&f->beat.pitch, -rate.y, hz);
    float roll_rate = notch(&f->beat.roll, rate.x, hz);
    f->pitch_rate = lowpass(f->pitch_rate, pitch_rate, 0.08f, CTRL_DT);
    f->roll_rate = lowpass(f->roll_rate, roll_rate, 0.08f, CTRL_DT);
    f->pitch_filtered = lowpass(f->pitch_filtered, f->pitch, 0.08f, CTRL_DT);
    f->roll_filtered = lowpass(f->roll_filtered, f->roll, 0.08f, CTRL_DT);
}

static float stick(uint16_t raw) {
    float s = clamp((raw - 992.0f)/820, -1, 1);
    if (fabsf(s) < 0.05f) return 0;
    return (s - copysignf(0.05f,s)) / 0.95f;
}

// The trim/feed-forward is inside the saturation test, so a limit cannot wind up I.
static float pid(float bias, float kp, float ki, float kd, float error, float measured_rate,
                 float *integral, float imax, float lo, float hi) {
    float pd = bias + kp*error - kd*measured_rate;
    if (!((pd + *integral >= hi && error > 0) || (pd + *integral <= lo && error < 0)))
        *integral = clamp(*integral + CTRL_DT*ki*error, -imax, imax);
    return clamp(pd + *integral, lo, hi);
}

static float height_loop(Flight *f, float pitch_stick) {
    const Baro *b = &f->baro;
    f->climb_ref = slew(f->climb_ref, 0.8f*pitch_stick, CTRL_DT*1.5f);
    if (fabsf(f->climb_ref) > 0.0001f) {
        f->climbing = true;
        f->height_ref = b->height;
    } else if (f->climbing) {
        f->climbing = false;
        f->height_ref = b->height + 0.5f*b->climb;
    }
    float g = f->cfg.height_pct*0.01f;
    float feed = 2.7f*f->climb_ref;
    return B3_TRIM_HZ + pid(feed, 1.5f*g, 0.15f*g, 2.0f*g, f->height_ref - b->height,
                             b->climb - f->climb_ref, &f->height_i, 3, B3_MIN_RUN_HZ - B3_TRIM_HZ,
                             fminf(3 + feed, f->achievable_hz - B3_TRIM_HZ));
}

uint16_t servo_pulse(const Config *c, unsigned side, float deflection) {
    int center = side ? c->right_us : c->left_us;
    int span = side ? c->right_span : c->left_span;
    int reverse = side ? c->right_reverse : c->left_reverse;
    float ratio = clamp(deflection / B3_THROW, -1, 1);
    return (uint16_t)(center + (reverse ? -span : span)*ratio + 0.5f);
}

static float motor_volts(const Flight *f, float hz) {
    // Model the mean winding voltage as back-EMF + friction + load. Ramp the
    // friction term in from zero; load_mv is extra IR drop at trim. Quadratic
    // load is a local fit, not a current or RPM measurement. Keep the previous
    // conservative no-load voltage ceiling and the independent PWM limit.
    const float ratio = hz / B3_TRIM_HZ;
    const float friction = B3_MOTOR_OHM * B3_MOTOR_IDLE_A * fminf(hz / B3_MIN_RUN_HZ, 1.0f);
    const float drop = friction + f->cfg.load_mv * 0.001f * ratio * ratio;
    return B3_V_PER_HZ * hz + fminf(drop, B3_MOTOR_OHM * B3_MOTOR_LIMIT_A);
}

static float achievable(const Flight *f) {
    // Monotone inversion of the same map used for PWM. Not a measured speed.
    float available = fminf(B3_V_PER_HZ*B3_NOLOAD_CAP_HZ,
                            f->battery_v*(f->cfg.esc_max_us - B3_MIN_PWM)*0.001f);
    float lo = 0, hi = B3_MAX_HZ;
    for (unsigned j = 0; j < 14; ++j) {
        float mid = 0.5f*(hi+lo);
        if (motor_volts(f,mid) <= available) lo = mid;
        else hi = mid;
    }
    return lo;
}

static uint16_t motor_pulse(const Flight *f, float hz) {
    if (hz <= 0 || !(f->battery_v >= 9.0f)) return B3_MIN_PWM;
    const float volts = motor_volts(f,hz);
    const float limited = fminf(volts, B3_V_PER_HZ * B3_NOLOAD_CAP_HZ);
    const float demand = B3_MIN_PWM + 1000.0f * limited / f->battery_v;
    return (uint16_t)clamp(demand, B3_MIN_PWM, f->cfg.esc_max_us);
}

static void control(Flight *f) {
    const uint16_t *ch = f->rc.ch;
    const float roll_s = stick(ch[0]), pitch_s = stick(ch[1]);
    float throttle = clamp((ch[2] - 250.0f)/1562.0f, 0, 1);
    Mode requested = ch[5] < 600 ? MANUAL : ch[5] < 1400 ? STABILIZE : ALTITUDE;
    if (!f->running && throttle > 0) {
        // First demand is the only available launch proxy; it is NOT a release sensor.
        f->running = true;
        f->release_ms = f->now;
    }
    f->achievable_hz = achievable(f);
    if (requested != ALTITUDE) f->hold_blocked = false;
    if (requested == ALTITUDE &&
        (!f->baro.fresh || f->achievable_hz < B3_TRIM_HZ + 0.25f || throttle <= 0 || f->out.hz < B3_MIN_RUN_HZ || f->hold_blocked)) {
        f->hold_blocked = true; // require a new switch edge after loss, even if pressure returns
        requested = STABILIZE;
    }
    if (requested == ALTITUDE && f->mode != ALTITUDE) {
        f->height_ref = f->baro.height;
        f->height_i = clamp(f->out.hz - B3_TRIM_HZ, -1.0f, 1.0f);
    }
    // The slew limiter below starts from last achievable output, not the uncapped request.
    f->takeover = requested == STABILIZE && f->hold_blocked && throttle > 0;
    f->mode = requested;
    float hz = 0;
    if (f->mode == ALTITUDE) {
        hz = height_loop(f, pitch_s);
    } else {
        f->height_i = f->climb_ref = 0;
        f->climbing = false;
        if (throttle > 0) hz = B3_MIN_RUN_HZ + (B3_MAX_HZ - B3_MIN_RUN_HZ)*throttle;
    }
    float trim = B3_ELEVATOR_TRIM + 0.001f*f->cfg.trim_mrad;
    float elevator, roll;
    if (f->mode == MANUAL) {
        f->pitch_i = f->roll_i = f->speed_trim = 0;
        f->pitch_ref = f->roll_ref = 0;
        elevator = clamp(trim + pitch_s*0.35f, -0.35f, 0.35f);
        roll = roll_s*0.17f;
    } else {
        // Ground speed cannot substitute for airspeed in wind. GPS trim is disabled.
        float correction = 0;
        // Share the climb transient with pitch. A thrust-only hold and an
        // absolute pitch target can accelerate into a dive on this airframe.
        if (f->mode == ALTITUDE) {
            // 421 g trim already includes the steady pitch. Use only path errors:
            // climb gain is close to 1 / design speed, with a reduced height term.
            float path = 0.095f*(f->climb_ref - f->baro.climb)
                         + 0.050f*(f->height_ref - f->baro.height);
            correction = clamp(correction + path, -0.070f, 0.070f);
        }
        f->speed_trim = lowpass(f->speed_trim, correction, 0.22f, CTRL_DT);
        f->pitch_ref = B3_PITCH_TRIM + f->speed_trim + (f->mode == ALTITUDE ? 0 : pitch_s*0.04f);
        f->roll_ref = roll_s*0.35f;
        float p = f->cfg.pitch_pct*0.01f;
        float r = f->cfg.roll_pct*0.01f;
        elevator = pid(trim, 0.8f*p, 0.8f*p, 0.06f*p, f->pitch_ref - f->pitch_filtered,
                       f->pitch_rate, &f->pitch_i, 0.3f, -0.35f, 0.35f);
        // Use proportional authority, not a kick on stick movement, for the
        // slower 4.1 rad/s elevons. Leave the 0.17 rad differential bound intact.
        roll = pid(0, r, 0.13f*r, 0.1f*r, f->roll_ref - f->roll_filtered,
                   f->roll_rate, &f->roll_i, 0.1f, -0.17f, 0.17f);
    }
    if (!f->running && f->mode != MANUAL) {
        f->pitch_i = f->roll_i = 0;
        elevator = trim;
        roll = 0;
    }
    if (!isfinite(elevator) || !isfinite(roll) || !isfinite(hz)) {
        f->flags |= BAD_MATH;
        return;
    }
    Outputs *out = &f->out;
    // Deflections are aerodynamic (positive trailing edge up), not joint angles.
    out->left_rad = slew(out->left_rad, clamp(elevator - roll, -B3_THROW, B3_THROW), B3_SERVO_SLEW*CTRL_DT);
    out->right_rad = slew(out->right_rad, clamp(elevator + roll, -B3_THROW, B3_THROW), B3_SERVO_SLEW*CTRL_DT);
    out->left_us = servo_pulse(&f->cfg, 0, out->left_rad);
    out->right_us = servo_pulse(&f->cfg, 1, out->right_rad);
    f->requested_hz = hz;
    f->limited = hz > f->achievable_hz;
    out->hz = hz > 0 ? fminf(f->achievable_hz, slew(out->hz, hz, B3_BEAT_SLEW*CTRL_DT)) : 0;
    out->esc_us = motor_pulse(f, out->hz);
}

static void parked(Flight *f) {
    f->out = (Outputs){.esc_us = B3_MIN_PWM, .left_us = (uint16_t)f->cfg.left_us,
                       .right_us = (uint16_t)f->cfg.right_us};
    f->pitch_i = f->roll_i = f->height_i = f->climb_ref = f->speed_trim = 0;
    f->mode = STABILIZE;
    f->hold_blocked = f->climbing = false;
    f->running = f->limited = f->takeover = f->beat_warning = false;
    f->requested_hz = f->achievable_hz = 0;
}

void flight_init(Flight *f, const Config *config) {
    Config c = *config;
    memset(f, 0, sizeof(*f));
    if (!config_valid(&c)) config_defaults(&c);
    f->cfg = c;
    f->state = CALIBRATING;
    f->q.w = 1;
    parked(f);
}

static uint16_t health(Flight *f, const Inputs *in) {
    uint16_t flags = 0;
    const float bat = in->battery_v, rail = in->rail_v;
    if (!in->permit) flags |= LOCKED;
    if (in->timing_error || (f->started && f->now - f->prev_ms != 1u)) flags |= OVERRUN;
    if (f->now - f->rc.last_rc_ms >= B3_RC_TIMEOUT) f->rc.valid = false;
    if (!f->rc.valid || (f->rc.seen_lq && (!f->rc.quality || f->now - f->rc.last_lq_ms > 1000)))
        flags |= BAD_RC;
    if (f->now - f->nav.fix_ms > B3_NAV_TIMEOUT) f->nav.fix = false;
    if (f->now - f->nav.height_ms > B3_NAV_TIMEOUT) f->nav.has_height = false;
    if (!f->nav.fix) flags |= NO_FIX;
    if (f->beat_warning) flags |= FAST_BEAT;
    if (!f->baro.fresh) flags |= NO_HEIGHT;
    if (!(bat >= 9.0f && bat <= 12.9f)) flags |= BAD_BAT;
    if (!(rail >= 4.0f && rail <= 5.6f)) flags |= BAD_RAIL;
    if (bat < 9.9f) {
        if (f->bat_bad_ms < 200) ++f->bat_bad_ms;
    } else f->bat_bad_ms = 0;
    if (rail < 4.80f) {
        if (f->rail_bad_ms < 30) ++f->rail_bad_ms;
    } else f->rail_bad_ms = 0;
    if (f->bat_bad_ms >= 200) flags |= BAD_BAT;
    if (f->rail_bad_ms >= 30) flags |= BAD_RAIL;
    if (bat < 10.5f) flags |= LOW_BAT;
    f->battery_v = isfinite(bat) ? bat : 0;
    f->rail_v = isfinite(rail) ? rail : 0;
    return flags;
}

static void trip(Flight *f) {
    f->trip = f->flags;
    f->state = FAILSAFE;
    f->arm_ready = false;
    f->ready_ms = 0;
    parked(f);
}

static void arm_logic(Flight *f) {
    const uint16_t fatal = BAD_RC | BAD_BAT | BAD_RAIL | BAD_IMU | IMU_MISMATCH |
                           OVERRUN | LOCKED | BAD_MATH;
    bool low = f->rc.ch[4] < 600, high = f->rc.ch[4] > 1400;
    if (f->state == ARMED) {
        if (f->flags & fatal) {
            trip(f);
        } else if (!high) {
            f->state = DISARMED;
            parked(f);
        }
        return;
    }
    // No automatic re-arm after USB removal, reboot, link recovery or sensor recovery.
    V3 up = vertical(f->q);
    bool upright = f->acc.z > 8.3f && mag2(sub(f->acc,mul(up,B3_G))) < 2.25f;
    bool good = upright && f->calibrated && !(f->flags & (fatal | DEGRADED | LOW_BAT)) &&
                f->mismatch_ms == 0 && f->rail_v >= 4.80f && f->rail_v <= 5.4f &&
                f->rc.ch[2] < 230 && f->rc.ch[5] < 1400 && mag2(f->rate) < 0.25f &&
                fabsf(f->pitch) < 0.60f && fabsf(f->roll) < 0.60f;
    if (good && low) {
        if (f->ready_ms < 500) ++f->ready_ms;
        if (f->ready_ms >= 500) {
            f->state = DISARMED;
            f->arm_ready = true;
        }
    } else {
        if (good && high && f->arm_ready) {
            f->state = ARMED;
            f->armed_ms = f->now;
            f->trip = 0;
        }
        f->ready_ms = 0;
        f->arm_ready = false;
    }
}

void flight_tick(Flight *f, const Inputs *in, uint32_t ms) {
    f->now = ms;
    barometer(f, in);
    f->flags = health(f, in);
    f->flags |= sense(f, in);
    f->started = true;
    f->prev_ms = ms;
    V3 sample_acc = f->acc;
    f->phase = !f->phase;
    if (!f->phase && f->calibrated && !(f->flags & BAD_IMU)) {
        V3 rate = mul(add(f->last_rate, f->rate), 0.5f);
        f->acc = mul(add(f->last_acc,sample_acc),0.5f);
        if (!orientation(f, rate)) f->flags |= BAD_MATH;
        else measurements(f, rate);
    }
    f->last_acc = f->acc = sample_acc;
    f->last_rate = f->rate;
    arm_logic(f);
    if (f->state == ARMED) {
        if (!f->phase) control(f);
        if (f->rc.ch[2] <= 250) {
            f->out.esc_us = B3_MIN_PWM;
            f->out.hz = 0;
        }
        if (f->flags & BAD_MATH) trip(f);
    }
}
