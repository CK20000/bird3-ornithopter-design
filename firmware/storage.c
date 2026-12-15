// SPDX-License-Identifier: Apache-2.0
// W25Q128JV: two independent settings sectors, then a non-wrapping log.
// Page program and 4 KiB erase are asynchronous, including maintenance over USB.
#include "platform.h"
#include <math.h>
#include <string.h>

#define SIZE_BYTES (16u*1024u*1024u)
#define SECTOR 4096u
#define LOG_BASE (2u*SECTOR)
#define CAPACITY ((SIZE_BYTES - LOG_BASE)/sizeof(LogRecord))
// The settings hold the IMU places and turns, whose defaults are facts of the board
// (board.h).  The schema word is made of the version of the settings list and of
// those facts (FNV-1a over whole words): a slot written by an image for another
// layout of the board, or for an older list, is not loaded, and nobody has to
// remember to count anything up when the board moves an IMU.
// Version 4: 421 g drive and tuning. Never reuse a 364 g ESC/trim calibration.
#define LIST_VERSION 5u
#define MIX(hash, word) (((hash) ^ (uint32_t)(word))*16777619u)
#define CONFIG_SCHEMA MIX(MIX(MIX(MIX(MIX(MIX(MIX(MIX(MIX(2166136261u, LIST_VERSION), \
    B3_IMU1_X_UM), B3_IMU1_Y_UM), B3_IMU1_Z_UM), B3_IMU1_QUARTERS), \
    B3_IMU2_X_UM), B3_IMU2_Y_UM), B3_IMU2_Z_UM), B3_IMU2_QUARTERS)
// Not one of the fixed words of the earlier images (millimetre keys; layout A).
_Static_assert(CONFIG_SCHEMA != 0x42334601u && CONFIG_SCHEMA != 0x42334602u &&
               CONFIG_SCHEMA != 0x482113b3u, "settings schema must reject old profiles");

typedef struct {
    uint32_t schema, generation;
    Config cfg;
    uint32_t crc;
} Settings;

_Static_assert(sizeof(LogRecord) == 64 && offsetof(LogRecord, crc) == 60, "log layout");
_Static_assert(sizeof(Settings) <= 256, "settings must fit a single NOR page");

typedef enum { IDLE, LOGGING, CLEAR_SLOT, COMMIT_SLOT, CLEAR_LOG, BROKEN } Job;
static struct {
    Job job;
    uint32_t started, next, address, last_log_ms;
    uint32_t slot, generation;
    ArmState previous;
    bool final_pending, loaded, recovery;
    Settings pending;
    LogRecord record;
} store;

static uint32_t checksum(const void *bytes, size_t length) {
    const uint8_t *p = bytes;
    uint32_t crc = ~0u;
    while (length--) {
        crc ^= *p++;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}

static bool read_flash(uint32_t addr, void *dst, size_t size) {
    return nor_io(0x03, addr, NULL, dst, size);
}

static bool command(Job job, uint32_t addr, const void *src, size_t n, uint32_t ms) {
    // WREN must be its own CS assertion. Verify WEL; protection or a missing
    // part must not silently advance either the journal or a parameter slot.
    uint8_t status = 0;
    if (!nor_io(0x06, NO_ADDR, NULL, NULL, 0) ||
        !nor_io(0x05, NO_ADDR, NULL, &status, 1) || (status & 3) != 2 ||
        !nor_io(n ? 0x02 : 0x20, addr, src, NULL, n)) {
        store.job = BROKEN;
        return false;
    }
    store.job = job;
    store.started = ms;
    store.address = addr;
    return true;
}

static bool blank(const LogRecord *s) {
    const uint8_t *data = (const uint8_t *)s;
    for (size_t i = 0; i < sizeof(*s); ++i) if (data[i] != 0xff) return false;
    return true;
}

static uint32_t record_addr(uint32_t index) {
    return LOG_BASE + (uint32_t)sizeof(LogRecord)*index;
}

static bool valid_slot(const Settings *s) {
    return s->schema == CONFIG_SCHEMA && checksum(s, offsetof(Settings, crc)) == s->crc &&
           config_valid(&s->cfg);
}

void store_open(Config *cfg) {
    memset(&store, 0, sizeof(store));
    config_defaults(cfg);
    store.job = BROKEN;
    uint8_t id[3], status;
    if (!nor_io(0x05, NO_ADDR, NULL, &status, 1) || (status & 1) ||
        !nor_io(0x9f, NO_ADDR, NULL, id, sizeof(id)) || id[0] != 0xef ||
        (id[1] != 0x40 && id[1] != 0x70) || id[2] != 0x18) return;
    bool found = false;
    unsigned valid_count = 0;
    uint32_t first_generation = 0;
    for (unsigned j = 0; j < 2; ++j) {
        Settings s;
        if (!read_flash(j*SECTOR, &s, sizeof(s))) return;
        if (valid_slot(&s)) {
            if (!valid_count) first_generation = s.generation;
            else if (s.generation - first_generation != 1u && first_generation - s.generation != 1u)
                store.recovery = true;
            ++valid_count;
        }
        if (valid_slot(&s) && (!found || (int32_t)(s.generation - store.generation) > 0)) {
            store.generation = s.generation;
            store.slot = j;
            *cfg = s.cfg;
            found = true;
        }
    }
    // A torn record is occupied, never overwritten. Erase proceeds from the end
    // backwards, preserving the occupied prefix across a normal power cycle.
    uint32_t first = 0, end = CAPACITY;
    while (first < end) {
        uint32_t middle = first + (end - first)/2;
        LogRecord r;
        if (!read_flash(record_addr(middle), &r, sizeof(r))) return;
        if (blank(&r)) end = middle;
        else first = middle + 1;
    }
    store.loaded = found;
    // A readable older slot is suitable for inspection, not an arming approval.
    store.recovery |= valid_count != 2;
    store.next = first;
    store.job = IDLE;
}

bool store_save(const Config *cfg, uint32_t now) {
    if (store.job != IDLE || !config_valid(cfg)) return false;
    store.pending = (Settings){CONFIG_SCHEMA, store.generation + 1, *cfg, 0};
    store.pending.crc = checksum(&store.pending, offsetof(Settings, crc));
    return command(CLEAR_SLOT, SECTOR*(1u - store.slot), NULL, 0, now);
}

bool store_erase_logs(uint32_t now) {
    if (store.job != IDLE || !store.next) return false;
    uint32_t addr = record_addr(store.next - 1) & ~(SECTOR - 1);
    return command(CLEAR_LOG, addr, NULL, 0, now);
}

bool store_read(uint32_t index, LogRecord *r) {
    return store.job == IDLE && index < store.next && read_flash(record_addr(index), r, sizeof(*r)) &&
           checksum(r, offsetof(LogRecord, crc)) == r->crc;
}

bool store_loaded(void) { return store.loaded; }
bool store_recovery(void) { return store.recovery; }
// No approved physical v4 profile exists. A future gate must match the approved
// generation, board and entire profile, never just the CRC of a readable slot.
bool store_approved(void) { return false; }
bool store_fault(void) { return store.job == BROKEN; }
bool store_busy(void) { return store.job != IDLE && store.job != BROKEN; }
bool store_full(void) { return store.next >= CAPACITY; }
uint32_t store_count(void) { return store.next; }

static int16_t scaled(float v, float gain) {
    float x = v*gain;
    if (!isfinite(x)) return 0;
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return (int16_t)x;
}

static void sample(const Flight *f, const Compass *mag) {
    LogRecord *s = &store.record;
    *s = (LogRecord){
        .ms = f->now, .lat_e7 = f->nav.fix ? f->nav.lat_e7 : 0,
        .lon_e7 = f->nav.fix ? f->nav.lon_e7 : 0,
        .height_mm = (int32_t)(1000*f->baro.height),
        .flags = f->flags | (f->state == FAILSAFE ? f->trip : 0),
        .battery_mv = (uint16_t)scaled(f->battery_v, 1000), .servo_mv = (uint16_t)scaled(f->rail_v, 1000),
        .esc_us = f->out.esc_us, .left_us = f->out.left_us, .right_us = f->out.right_us,
        .pitch_mrad = scaled(f->pitch, 1000), .roll_mrad = scaled(f->roll, 1000),
        .pitch_rate_mrad = scaled(f->pitch_rate, 1000), .roll_rate_mrad = scaled(f->roll_rate, 1000),
        .pitch_sp_mrad = scaled(f->pitch_ref, 1000), .roll_sp_mrad = scaled(f->roll_ref, 1000),
        .climb_mm_s = scaled(f->baro.climb, 1000), .acc_z_cms2 = scaled(f->acc.z, 100),
        .target_cm = scaled(f->height_ref, 100), .mag_x = mag->valid ? mag->x : 0,
        .mag_y = mag->valid ? mag->y : 0, .mag_z = mag->valid ? mag->z : 0,
        .beat_mhz = (uint16_t)scaled(f->beat.hz, 1000), .demand_mhz = (uint16_t)scaled(f->out.hz, 1000),
        .speed_cms = f->nav.fix ? (uint16_t)scaled(f->nav.speed_ms, 100) : 0,
        .state = (uint8_t)f->state, .mode = (uint8_t)f->mode
    };
    s->crc = checksum(s, offsetof(LogRecord, crc));
}

static void poll_store(uint32_t now) {
    uint8_t status;
    if (now - store.started > 600 || !nor_io(0x05, NO_ADDR, NULL, &status, 1)) {
        store.job = BROKEN;
        return;
    }
    if (status & 1) return;
    uint32_t addr = store.address;
    switch (store.job) {
    case CLEAR_SLOT:
        command(COMMIT_SLOT, addr, &store.pending, sizeof(Settings), now);
        break;
    case COMMIT_SLOT: {
        Settings s;
        if (!read_flash(addr, &s, sizeof(s)) || !valid_slot(&s) ||
            memcmp(&s, &store.pending, sizeof(s))) {
            store.job = BROKEN;
            break;
        }
        store.slot = addr/SECTOR;
        store.generation = s.generation;
        store.job = IDLE;
        break;
    }
    case LOGGING: {
        LogRecord r;
        if (!read_flash(addr, &r, sizeof(r)) || memcmp(&r, &store.record, sizeof(r))) {
            store.job = BROKEN;
            break;
        }
        ++store.next;
        store.job = IDLE;
        break;
    }
    case CLEAR_LOG: {
        LogRecord r;
        if (!read_flash(addr, &r, sizeof(r)) || !blank(&r)) {
            store.job = BROKEN;
            break;
        }
        store.next = (addr - LOG_BASE)/sizeof(LogRecord);
        store.job = IDLE;
        if (store.next) store_erase_logs(now);
        break;
    }
    default: break;
    }
}

void store_service(const Flight *f, const Compass *mag) {
    if (store_busy()) poll_store(f->now);
    if (store.previous == ARMED && f->state != ARMED) store.final_pending = true;
    bool take = store.final_pending || (f->state == ARMED &&
                (store.previous != ARMED || f->now - store.last_log_ms >= 10));
    store.previous = f->state;
    if (take && !store_full() && store.job == IDLE) {
        store.final_pending = false;
        store.last_log_ms = f->now;
        sample(f, mag);
        command(LOGGING, record_addr(store.next), &store.record, sizeof(LogRecord), f->now);
    }
}
