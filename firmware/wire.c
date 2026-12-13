// SPDX-License-Identifier: Apache-2.0
// Framing and conversions kept independent of the UART, SPI and I2C drivers.
#include "bird3.h"
#include <math.h>
#include <string.h>

uint8_t crsf_crc(const uint8_t *p, size_t length) {
    uint8_t crc = 0;
    while (length--) {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint8_t)((crc << 1) ^ (crc & 0x80 ? 0xd5 : 0));
    }
    return crc;
}

static void packet(Radio *rc, uint32_t ms) {
    const uint8_t *frame = rc->packet, *payload = frame + 3;
    if (frame[2] == 0x14 && frame[1] == 12 && payload[2] <= 100) {
        rc->quality = payload[2];
        rc->last_lq_ms = ms;
        rc->seen_lq = true;
        return;
    }
    if (frame[2] != 0x16 || frame[1] != 24) return;
    // Packed little-endian bit stream, not compiler-dependent bitfields.
    uint16_t values[16];
    uint32_t stash = 0;
    unsigned bits = 0;
    for (int i = 0; i < 16; ++i) {
        while (bits < 11) {
            stash |= (uint32_t)*payload++ << bits;
            bits += 8;
        }
        values[i] = stash & 2047;
        if (i < 6 && (values[i] < 50 || values[i] > 1950)) {
            rc->valid = false;
            return;
        }
        stash >>= 11;
        bits -= 11;
    }
    memcpy(rc->ch, values, sizeof(values));
    rc->last_rc_ms = ms;
    rc->valid = true;
}

void crsf_byte(Radio *rc, uint8_t b, uint32_t ms) {
    if (ms - rc->last_byte_ms > 3 || rc->used >= sizeof(rc->packet)) rc->used = 0;
    rc->last_byte_ms = ms;
    rc->packet[rc->used++] = b;
    while (rc->used) {
        size_t consumed = 1;
        if (rc->packet[0] == 0xc8) {
            if (rc->used < 2) return;
            size_t n = rc->packet[1];
            if (n >= 2 && n <= 62) {
                if (rc->used < n + 2) return;
                if (crsf_crc(rc->packet + 2, n - 1) == rc->packet[n + 1]) {
                    packet(rc, ms);
                    consumed = n + 2;
                }
            }
        }
        rc->used -= (uint8_t)consumed;
        memmove(rc->packet, rc->packet + consumed, rc->used);
    }
}

static void be16(uint8_t *p, int32_t v) {
    p[0] = (uint8_t)((uint32_t)v >> 8);
    p[1] = (uint8_t)v;
}

static void be32(uint8_t *p, int32_t v) {
    be16(p, (int32_t)((uint32_t)v >> 16));
    be16(p + 2, v);
}

size_t crsf_telemetry(const Flight *f, unsigned slot, uint8_t output[32]) {
    uint8_t *p = output + 3;
    size_t n = 0;
    output[0] = 0xc8;
    switch (slot % 4) {
    case 0:
        output[2] = 0x08;
        n = 8;
        memset(p, 0, n); // no current sensor; do not integrate fabricated charge
        be16(p, (int32_t)(f->battery_v*10 + 0.5f));
        break;
    case 1:
        output[2] = 0x1e;
        n = 6;
        be16(p, (int32_t)(f->pitch*10000));
        be16(p + 2, (int32_t)(f->roll*10000));
        be16(p + 4, (int32_t)(-f->yaw*10000)); // clockwise positive, relative
        break;
    case 2:
        if (f->nav.fix && f->nav.has_height) {
            output[2] = 0x02;
            n = 15;
            be32(p, f->nav.lat_e7);
            be32(p + 4, f->nav.lon_e7);
            be16(p + 8, (int32_t)(36*f->nav.speed_ms));
            be16(p + 10, (int32_t)(100*f->nav.course_deg));
            be16(p + 12, (int32_t)(1000 + f->nav.altitude_m));
            p[14] = f->nav.sats;
        } else if (f->baro.fresh) {
            output[2] = 0x07;
            n = 2;
            be16(p, (int32_t)(100*f->baro.climb));
        } else return 0;
        break;
    default: {
        output[2] = 0x21;
        const char *label = f->state == FAILSAFE ? "FAILSAFE" :
                            f->state == CALIBRATING ? "CAL" : f->flags & LOCKED ? "LOCKED" :
                            f->state != ARMED ? (f->arm_ready ? "READY" : "SAFE") :
                            f->mode == ALTITUDE ? "HOLD" : f->mode == MANUAL ? "MAN" : "STAB";
        n = strlen(label) + 1;
        memcpy(p, label, n);
        break;
    }
    }
    output[1] = (uint8_t)(n + 2);
    p[n] = crsf_crc(output + 2, n + 1);
    return n + 4;
}

static uint16_t le16(const uint8_t *p) {
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static int32_t le32(const uint8_t *p) {
    return (int32_t)((uint32_t)le16(p) | (uint32_t)le16(p + 2) << 16);
}

static void pvt(const uint8_t *p, Nav *n, uint32_t ms) {
    if (p[2] != 1 || p[3] != 7 || le16(p + 4) != 92) return;
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 98; ++i) {
        a += p[i];
        b += a;
    }
    if (a != p[98] || b != p[99]) return;
    p += 6;
    n->receiving = true;
    n->sentence_ms = ms;
    n->sats = p[23];
    n->lon_e7 = le32(p + 24);
    n->lat_e7 = le32(p + 28);
    n->altitude_m = 0.001f*le32(p + 36);
    n->speed_ms = 0.001f*le32(p + 60);
    n->course_deg = 0.00001f*le32(p + 64);
    if (n->course_deg < 0) n->course_deg += 360;
    n->fix = (p[20] == 3 || p[20] == 4) && (p[21] & 1) &&
             n->lat_e7 >= -900000000 && n->lat_e7 <= 900000000 &&
             n->lon_e7 >= -1800000000 && n->lon_e7 <= 1800000000 &&
             n->speed_ms >= 0 && n->speed_ms < 150 && fabsf(n->altitude_m) < 20000 &&
             n->course_deg >= 0 && n->course_deg <= 360;
    n->has_height = n->fix;
    if (n->fix) n->fix_ms = n->height_ms = ms;
}

static int hex_digit(char c) {
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= '0' && c <= '9') return c - '0';
    return -1;
}

// Bounded decimal conversion, no scanf, heap or locale requirements.
static bool number(const char *s, float *out) {
    bool negative = *s == '-';
    if (negative) ++s;
    bool point = false, digit = false;
    float v = 0, scale = 1;
    for (; *s; ++s) {
        if (*s == '.' && !point) {
            point = true;
        } else if (*s >= '0' && *s <= '9') {
            digit = true;
            if (point) scale *= 0.1f;
            v = point ? v + (*s - '0')*scale : v*10 + (*s - '0');
            if (v > 100000) return false;
        } else return false;
    }
    *out = negative ? -v : v;
    return digit;
}

static bool coord(const char *s, const char *hemi, bool latitude, int32_t *result) {
    int deg = 0;
    if (!hemi[0] || hemi[1]) return false;
    if (latitude ? (*hemi != 'N' && *hemi != 'S') : (*hemi != 'E' && *hemi != 'W')) return false;
    for (int i = 0; i < (latitude ? 2 : 3); ++i) {
        if (*s < '0' || *s > '9') return false;
        deg = 10*deg + (*s++ - '0');
    }
    float minutes;
    int maxdeg = latitude ? 90 : 180;
    if (!number(s, &minutes) || minutes < 0 || minutes >= 60 || deg > maxdeg ||
        (deg == maxdeg && minutes > 0)) return false;
    int32_t v = deg*10000000 + (int32_t)(minutes*(10000000.0f/60) + 0.5f);
    *result = *hemi == 'S' || *hemi == 'W' ? -v : v;
    return true;
}

static void nmea(char *s, Nav *n, uint32_t ms) {
    char *star = strchr(s, '*');
    if (!star || strlen(star) != 3 || star - s < 6) return;
    uint8_t sum = 0;
    for (char *ch = s + 1; ch < star; ++ch) sum ^= (uint8_t)*ch;
    if (hex_digit(star[1]) != (sum >> 4) || hex_digit(star[2]) != (sum & 15)) return;
    *star = 0;
    char *fields[16] = {s};
    unsigned count = 1;
    for (char *ch = s; ch < star && count < 16; ++ch) {
        if (*ch == ',') {
            *ch = 0;
            fields[count++] = ch + 1;
        }
    }
    if (strlen(fields[0]) != 6 || count < 10) return;
    if (!strcmp(s + 3, "RMC")) {
        float speed = 0, course = 0;
        n->fix = !strcmp(fields[2], "A") &&
                 coord(fields[3], fields[4], true, &n->lat_e7) &&
                 coord(fields[5], fields[6], false, &n->lon_e7) &&
                 number(fields[7], &speed) && speed >= 0 && speed < 290 &&
                 (!*fields[8] || number(fields[8], &course)) && course >= 0 && course <= 360;
        n->speed_ms = speed*0.51444444f;
        n->course_deg = course;
        if (n->fix) n->fix_ms = ms;
    } else if (!strcmp(s + 3, "GGA")) {
        float sats;
        n->has_height = fields[6][0] >= '1' && fields[6][0] <= '5' &&
                        number(fields[7], &sats) && sats >= 0 && sats <= 255 &&
                        number(fields[9], &n->altitude_m) && fabsf(n->altitude_m) < 20000;
        if (n->has_height) {
            n->sats = (uint8_t)sats;
            n->height_ms = ms;
        }
    } else return;
    n->receiving = true;
    n->sentence_ms = ms;
}

void gps_byte(GpsParser *p, Nav *n, uint8_t b, uint32_t ms) {
    if (ms - p->last_ms > 50 || p->used >= sizeof(p->data) - 1) p->used = 0;
    p->last_ms = ms;
    if (!p->used && b != '$' && b != 0xb5) return;
    if (p->used == 1 && p->data[0] == 0xb5 && b != 0x62) {
        p->used = 0;
        if (b != '$' && b != 0xb5) return;
    }
    if (b == '$' && p->data[0] == '$') p->used = 0;
    p->data[p->used++] = b;
    if (p->data[0] == '$') {
        if (b == '\r' || b == '\n') {
            p->data[p->used - 1] = 0;
            nmea((char *)p->data, n, ms);
            p->used = 0;
        }
    } else if (p->used >= 6) {
        unsigned length = le16(p->data + 4) + 8u;
        if (length >= sizeof(p->data)) p->used = 0;
        else if (p->used == length) {
            pvt(p->data, n, ms);
            p->used = 0;
        }
    }
}

static int32_t sign_extend(uint32_t x, unsigned bits) {
    uint32_t sign = 1u << (bits - 1);
    return (int32_t)(x & (sign - 1)) - (int32_t)(x & sign);
}

static int32_t signed16(const uint8_t *p) {
    return sign_extend(((uint32_t)p[0] << 8) | p[1], 16);
}

static int32_t signed24(const uint8_t *p) {
    return sign_extend(((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2], 24);
}

bool dps_decode(DpsCal *c, const uint8_t p[18]) {
    c->c0  = sign_extend((p[0] << 4) | (p[1] >> 4), 12);
    c->c1  = sign_extend(((p[1] & 15) << 8) | p[2], 12);
    c->c00 = sign_extend((p[3] << 12) | (p[4] << 4) | (p[5] >> 4), 20);
    c->c10 = sign_extend(((p[5] & 15) << 16) | (p[6] << 8) | p[7], 20);
    c->c01 = signed16(p + 8);
    c->c11 = signed16(p + 10);
    c->c20 = signed16(p + 12);
    c->c21 = signed16(p + 14);
    c->c30 = signed16(p + 16);
    return c->c00 > 0 && c->c10 != 0;
}

float dps_pressure(const DpsCal *c, const uint8_t raw[6]) {
    float p = signed24(raw) / 3670016.0f;
    float t = signed24(raw + 3) / 1572864.0f;
    return c->c00 + p*(c->c10 + p*(c->c20 + p*c->c30)) +
           t*(c->c01 + p*(c->c11 + p*c->c21));
}
