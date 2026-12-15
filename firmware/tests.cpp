// SPDX-License-Identifier: Apache-2.0
// C++17 host tests. Firmware modules are compiled as C11, exactly as on the target.
#include "platform.h"
#include "ornithopter/flight_sim.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace sim = ornithopter;

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error( \
    std::string("check at line ") + std::to_string(__LINE__) + ": " #condition); } while (false)

static V3 as_vec(sim::Vec3 v) {
    return {float(v.x), float(v.y), float(v.z)};
}

// Each sensor reports in its own axes. This turns a board-frame vector (forward,
// left, up) into what the chip at position j reads on the board: the inverse of
// the quarter turns in board.h, written out independently of control.c.
static V3 chip_axes(int j, V3 b) {
    switch (j ? B3_IMU2_QUARTERS : B3_IMU1_QUARTERS) {
    case 1: return {b.y, -b.x, b.z};
    case 2: return {-b.x, -b.y, b.z};
    case 3: return {-b.y, b.x, b.z};
    default: return b;
    }
}

static const sim::Vec3 kGyroBias[2] = {{0.008, -0.005, 0.001}, {-0.011, 0.003, -0.002}};  // board axes
// Centre of the board (mid-plane) in the simulator's body frame, and the way from
// the centre of gravity at zero joint angles to it, as control.c assumes it [m].
// simulate() compares the second with the aircraft data.
static const sim::Vec3 kBoardCentre{0.128, 0.023, -0.0082};
static const sim::Vec3 kCgToBoard = kBoardCentre -
    sim::Vec3{B3_CG_X_MM, B3_CG_Y_MM, B3_CG_Z_MM} * 0.001;

// Invert the running range of channel 3, not the motor model. This is the same
// pilot setting for open-loop cruise and for entry into the hold.
static uint16_t trim_channel() {
    return uint16_t(std::lround(250 + 1562*(B3_TRIM_HZ - B3_MIN_RUN_HZ)/(B3_MAX_HZ - B3_MIN_RUN_HZ)));
}

struct Rig {
    Flight f{};
    Inputs in{};
    uint32_t ms = 0;
    std::array<uint16_t, 16> channels{};

    explicit Rig(double pitch_up = 0, double roll_right = 0) {
        Config c;
        config_defaults(&c);
        flight_init(&f, &c);
        in.battery_v = 12.35f;
        in.rail_v = 5;
        in.permit = true; // simulate a commissioned board, not the shipped arming lock
        const sim::Vec3 up{B3_G*std::sin(pitch_up), B3_G*std::cos(pitch_up)*std::sin(roll_right),
                           B3_G*std::cos(pitch_up)*std::cos(roll_right)};
        for (int j = 0; j < 2; ++j) {
            in.imu[j].fresh = true;
            in.imu[j].accel = chip_axes(j, as_vec(up));
            in.imu[j].gyro = chip_axes(j, as_vec(kGyroBias[j]));
        }
        channels.fill(992);
        channels[2] = channels[4] = 172;
    }

    // Generate complete on-wire receiver packets (including every switch and CRC).
    void rc(bool corrupt = false) {
        uint8_t frame[26] = {0xc8, 24, 0x16};
        unsigned offset = 0;
        for (auto ch : channels) {
            for (int i = 0; i < 11; ++i, ++offset)
                frame[3 + offset/8] |= ((ch >> i) & 1u) << (offset%8);
        }
        frame[25] = crsf_crc(frame + 2, 23) ^ (corrupt ? 1 : 0);
        for (auto b : frame) crsf_byte(&f.rc, b, ms);
    }

    void tick(bool receive = true) {
        if (receive && ms % 4 == 0) rc();
        flight_tick(&f, &in, ms++);
        CHECK(f.out.esc_us >= 1000 && f.out.esc_us <= f.cfg.esc_max_us);
        CHECK(f.out.left_us >= 1000 && f.out.left_us <= 2000);
        CHECK(f.out.right_us >= 1000 && f.out.right_us <= 2000);
        CHECK(f.out.hz >= 0 && f.out.hz <= B3_MAX_HZ);
        CHECK(f.state == ARMED || f.out.esc_us == B3_MIN_PWM);
    }

    void wait(int n) {
        while (n-- > 0) tick();
    }

    void arm() {
        wait(2200);
        CHECK(f.arm_ready);
        channels[4] = 1811;
        wait(100);
        CHECK(f.state == ARMED && f.out.esc_us == B3_MIN_PWM);
    }
};


static void flight_checks() {
    Config c;
    config_defaults(&c);
    CHECK(config_valid(&c));
    CHECK(!config_set(&c, "bogus", 0));
    CHECK(!config_set(&c, "right_us", 1010));
    CHECK(config_set(&c, "left_span", 500));
    CHECK(!config_set(&c, "left_us", 1510));
    CHECK(c.left_us == 1500 && servo_pulse(&c, 0, -0.6f) == 1000);
    CHECK(servo_pulse(&c, 1, -0.6f) == 1900);
    CHECK(config_set(&c, "imu2_x_um", 3000));
    CHECK(config_set(&c, "imu2_y_um", 7000));    // 3 mm, 7 mm: inside the 8 mm circle
    CHECK(!config_set(&c, "imu2_x_um", 5000));   // 5 mm, 7 mm: outside
    CHECK(c.imu2_x_um == 3000);                  // a refused value changes nothing
    CHECK(!config_set(&c, "imu2_x_mm", 3));      // the old millimetre keys are gone
    V3 corrected = remove_lever({-0.8f, 0.6f, B3_G}, {0,0,2}, {0,0,3}, {0.2f,0,0});
    CHECK(std::abs(corrected.x) < 1e-5 && std::abs(corrected.y) < 1e-5);
    CHECK(std::abs(corrected.z - B3_G) < 1e-5);
    {
        Rig r;
        r.in.imu[0].gyro.x = 0.5f;
        r.wait(2000);
        CHECK(!r.f.calibrated && !r.f.arm_ready);
        r.in.imu[0].gyro.x = 0.005f;
        r.channels[4] = 1811; // switch already high at boot
        r.wait(2500);
        CHECK(r.f.calibrated && r.f.state == DISARMED && !r.f.arm_ready);
        r.channels[2] = 995;
        r.channels[4] = 172;
        r.wait(520);
        CHECK(!r.f.arm_ready);
        r.channels[2] = 172;
        r.in.permit = false;
        r.wait(600);
        CHECK(!r.f.arm_ready && (r.f.flags & LOCKED));
        r.channels[4] = 1811;
        r.in.permit = true;
        r.wait(600);
        CHECK(r.f.state == DISARMED);
    }
    {
        Rig r;
        r.arm();
        r.channels[2] = 1811;
        r.channels[0] = 1811;
        r.channels[5] = 172;
        r.wait(100);
        CHECK(r.f.mode == MANUAL && r.f.out.hz <= 0.601f);
        CHECK(r.f.out.left_rad < r.f.out.right_rad);
        r.wait(1900);
        CHECK(r.f.out.esc_us > 1550 && r.f.limited && r.f.requested_hz > 10.4f);
        CHECK(r.f.out.hz <= r.f.achievable_hz && r.f.out.hz < B3_NOLOAD_CAP_HZ);
        r.channels[2] = 172;
        r.wait(5);
        CHECK(r.f.out.esc_us == B3_MIN_PWM);
        r.channels[2] = 1100;
        r.wait(500);
        CHECK(r.f.out.esc_us > B3_MIN_PWM);
        r.channels[4] = 172;
        r.wait(4);
        CHECK(r.f.state == DISARMED && r.f.out.esc_us == B3_MIN_PWM);
    }
    {
        Rig r;
        r.ms = UINT32_MAX - 2500;
        r.arm();
        r.channels[2] = 1200;
        r.wait(900); // cross millis wrap
        CHECK(r.f.state == ARMED && r.f.out.esc_us > 1100);
        for (int i = 0; i < 110; ++i) {
            if (i % 4 == 0) r.rc(true);
            r.tick(false);
        }
        CHECK(r.f.state == FAILSAFE && (r.f.trip & BAD_RC));
        r.wait(500);
        CHECK(r.f.state == FAILSAFE);
        r.channels[2] = r.channels[4] = 172;
        r.wait(600);
        CHECK(r.f.arm_ready);
        r.channels[4] = 1811;
        r.wait(5);
        CHECK(r.f.state == ARMED);
        uint8_t stats[14] = {0xc8,12,0x14,50,50,0};
        stats[13] = crsf_crc(stats + 2, 11);
        for (uint8_t byte : stats) crsf_byte(&r.f.rc, byte, r.ms);
        r.tick();
        CHECK(r.f.state == FAILSAFE && (r.f.trip & BAD_RC));
    }
    {
        Rig r;
        r.arm();
        r.channels[2] = 1811;
        r.wait(1800);
        for (int i = 0; i < 1200; ++i) {
            for (Imu &imu : r.in.imu) imu.accel.z = B3_G + 4*std::sin(2*B3_PI*11.5f*i/1000);
            r.tick();
        }
        CHECK(r.f.state == ARMED && (r.f.flags & FAST_BEAT));
        CHECK(r.f.beat.hz == 0); // harmonics are advisory, not a reliable speed trip
    }
    {
        // Body-axis servo slew and crank slew have different units and values.
        Rig r;
        r.arm();
        r.channels[0] = r.channels[1] = 1811;
        r.channels[5] = 172; // direct mix, full pitch and roll
        r.channels[2] = trim_channel();
        const float previous = r.f.out.right_rad;
        r.wait(20);
        CHECK(std::abs(r.f.out.right_rad - previous - B3_SERVO_SLEW*0.020f) < 1e-5f);
        CHECK(std::abs(r.f.out.hz - B3_BEAT_SLEW*0.020f) < 1e-5f);
        r.wait(1150);
        CHECK(std::abs(r.f.out.hz - B3_TRIM_HZ) <= (B3_MAX_HZ - B3_MIN_RUN_HZ)/3124 + 1e-5f);
        const double back_emf = 2*sim::kPi*B3_GEAR_RATIO*B3_MOTOR_KE;
        const double target = back_emf*B3_TRIM_HZ + B3_MOTOR_OHM*B3_MOTOR_IDLE_A + 0.001*r.f.cfg.load_mv;
        for (float supply : {12.6f, 11.1f, 10.5f}) {
            r.in.battery_v = supply;
            r.wait(6);
            CHECK(std::abs((r.f.out.esc_us-1000)*supply*0.001 - target) < 0.016);
            CHECK(r.f.out.esc_us <= r.f.cfg.esc_max_us);
        }
        r.channels[2] = 1811;
        r.wait(1000);
        CHECK((r.f.out.esc_us-1000)*0.0105 <= back_emf*B3_NOLOAD_CAP_HZ + 1e-5);
        r.channels[2] = 172;
        r.wait(5);
        CHECK(r.f.out.esc_us == B3_MIN_PWM && r.f.out.hz == 0);
    }
    for (int fault = 0; fault < 8; ++fault) {
        Rig r;
        r.arm();
        r.channels[2] = 900;
        r.wait(1000);
        uint16_t cause = 0;
        switch (fault) {
        case 0:
            r.in.imu[0].fresh = r.in.imu[1].fresh = false;
            cause = BAD_IMU;
            break;
        case 1:
            r.in.imu[1].gyro.x = 1.0f;
            cause = IMU_MISMATCH;
            break;
        case 2:
            r.in.battery_v = 9.75f;
            cause = BAD_BAT;
            break;
        case 3:
            r.in.rail_v = 4.15f;
            cause = BAD_RAIL;
            break;
        case 4:
            r.in.permit = false;
            cause = LOCKED;
            break;
        case 5:
            r.ms += 2;
            cause = OVERRUN;
            break;
        case 6:
            r.in.battery_v = NAN;
            cause = BAD_BAT;
            break;
        default:
            r.in.imu[0].gyro.z = NAN;
            r.in.imu[1].accel.z = -200;
            cause = BAD_IMU;
            break;
        }
        r.wait(200);
        CHECK(r.f.state == FAILSAFE && (r.f.trip & cause));
        CHECK(r.f.out.left_us == r.f.cfg.left_us && r.f.out.right_us == r.f.cfg.right_us);
    }
    {
        Rig r;
        r.arm();
        r.channels[2] = trim_channel();
        float max_abs_alt = 0;
        for (int i = 0; i < 5000; ++i) {
            r.in.new_pressure = i*32 % 1000 < 32;
            r.in.pressure_pa = 101325 + 12*std::sin(2*B3_PI*5*i/1000);
            r.tick();
            if (i > 2000) max_abs_alt = std::max(max_abs_alt, std::abs(r.f.baro.height));
        }
        CHECK(r.f.baro.fresh && max_abs_alt < 0.17f); // ~1 m raw pressure ripple
        r.channels[5] = 1811;
        r.in.new_pressure = false;
        r.wait(20);
        CHECK(r.f.mode == ALTITUDE);
        r.wait(200);
        CHECK(r.f.mode == STABILIZE && r.f.hold_blocked && (r.f.flags & NO_HEIGHT));
        for (int i = 0; i < 1000; ++i) {
            r.in.new_pressure = i%31 == 0;
            r.in.pressure_pa = 101325 + std::sin(i*0.03f);
            r.tick();
        }
        CHECK(r.f.baro.fresh && r.f.mode == STABILIZE);
        r.channels[5] = 992;
        r.wait(10);
        r.channels[5] = 1811;
        r.wait(10);
        CHECK(r.f.mode == ALTITUDE);
        r.channels[2] = 172;
        r.wait(5);
        CHECK(r.f.out.hz == 0 && r.f.out.esc_us == 1000 && r.f.mode == STABILIZE);
    }
    std::puts("PASS configuration, calibration, motion interlocks, mixer, baro ripple/loss, rollover, overspeed, faults");
}

static void wire_checks() {
    CHECK(crsf_crc(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0xbc);
    Rig r;
    r.ms = 40;
    r.channels[0] = 1127;
    r.channels[15] = 1911;
    r.rc(true);
    CHECK(!r.f.rc.valid);
    for (unsigned b : {0x55u, 0xc8u, 0xffu, 0xc8u, 4u, 0x16u})
        crsf_byte(&r.f.rc, uint8_t(b), r.ms);
    r.rc();
    CHECK(r.f.rc.valid && r.f.rc.last_rc_ms == 40);
    CHECK(!std::memcmp(r.channels.data(), r.f.rc.ch, 32));
    r.channels[1] = 0;
    r.rc();
    CHECK(!r.f.rc.valid);
    GpsParser p{};
    auto &n = r.f.nav;
    auto send = [&](const std::string &line) {
        for (char ch : line) gps_byte(&p, &n, uint8_t(ch), r.ms);
    };
    send("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*00\r\n");
    CHECK(!n.fix);
    send("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    send("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n");
    CHECK(n.fix && n.has_height && n.sats == 8 && std::abs(n.altitude_m - 545.4) < 0.01);
    CHECK(std::abs(n.lat_e7 - 481173000) <= 3 && std::abs(n.lon_e7 - 115166667) <= 3);
    CHECK(std::abs(n.speed_ms - 11.5235) < 0.002);
    uint8_t pvt[100] = {0xb5,0x62,1,7,92,0};
    pvt[6 + 20] = 3;
    pvt[6 + 21] = 1;
    pvt[6 + 23] = 12;
    auto set32 = [&pvt](unsigned pos, uint32_t word) {
        for (int i = 0; i < 4; ++i) pvt[6 + pos + i] = uint8_t(word >> (8*i));
    };
    set32(24, uint32_t(-1102740));
    set32(28, 510162477);
    set32(36, 21256);
    set32(60, 9600);
    set32(64, 16200000);
    for (int i = 2; i < 98; ++i) {
        pvt[98] += pvt[i];
        pvt[99] += pvt[98];
    }
    for (auto b : pvt) gps_byte(&p, &n, b, r.ms);
    CHECK(n.fix && n.sats == 12 && n.lon_e7 == -1102740 && n.lat_e7 == 510162477);
    CHECK(std::abs(n.speed_ms - 9.6) < 0.001 && std::abs(n.course_deg - 162) < 0.01);
    r.ms = 1000;
    pvt[99] ^= 1;
    for (auto b : pvt) gps_byte(&p, &n, b, r.ms);
    CHECK(n.fix_ms == 40);
    r.f.battery_v = 11.5f;
    for (int slot = 0; slot < 4; ++slot) {
        uint8_t data[32];
        size_t count = crsf_telemetry(&r.f, slot, data);
        CHECK(count > 3 && count <= 32 && data[1] + 2u == count);
        CHECK(crsf_crc(data + 2, count - 3) == data[count - 1]);
        if (slot == 0) CHECK(data[2] == 8 && data[3] == 0 && data[4] == 115);
        if (slot == 2) CHECK(data[2] == 2 && data[17] == 12);
    }
    // DPS310: coefficients cross byte boundaries, some negative. P=-0.5, T=+0.25.
    const uint8_t coeff[] = {0xff,0xe0,0x14, 0x18,0x6a,0x0f,0xfc,0x18,
                            0,4, 0xff,0xf8, 0,12, 0,16, 0xff,0xec};
    const uint8_t raw[] = {0xe4,0,0, 0x06,0,0};
    DpsCal d{};
    CHECK(dps_decode(&d, coeff));
    CHECK(d.c0 == -2 && d.c1 == 20 && d.c00 == 100000 && d.c10 == -1000);
    CHECK(std::abs(dps_pressure(&d, raw) - 100508.5f) < 0.02f);
    std::puts("PASS CRSF packed channels/CRC/telemetry, NMEA, UBX NAV-PVT and DPS310 signed coefficients");
}


// Model the SPI NOR's command boundaries, busy interval, one-way programming and
// 256-byte page limit. No files, physical flash or target programming involved.
namespace mock {
static std::vector<uint8_t> cells(16u*1024*1024, 0xff);
static bool writable = false, corrupt_next = false, absent = false;
static int busy = 0;
}

extern "C" bool nor_io(uint8_t command, uint32_t addr, const void *tx, void *rx, size_t n) {
    using namespace mock;
    if (absent) return false;
    auto dst = static_cast<uint8_t *>(rx);
    auto src = static_cast<const uint8_t *>(tx);
    if (command == 0x05) {
        CHECK(n == 1 && dst);
        *dst = (busy ? 1 : 0) | (writable ? 2 : 0);
        if (busy) --busy;
        return true;
    }
    CHECK(!busy);
    if (command == 0x9f) {
        CHECK(dst && n == 3);
        dst[0] = 0xef;
        dst[1] = 0x40;
        dst[2] = 0x18;
    } else if (command == 0x06) {
        writable = true;
    } else if (command == 0x03) {
        CHECK(dst && addr + n <= cells.size());
        std::memcpy(dst, cells.data() + addr, n);
    } else if (command == 0x20) {
        CHECK(writable && addr%4096 == 0 && addr + 4096 <= cells.size());
        std::fill_n(cells.begin() + addr, 4096, 0xff);
        writable = false;
        busy = 2;
    } else if (command == 0x02) {
        CHECK(writable && src && addr + n <= cells.size() && addr%256 + n <= 256);
        for (size_t i = 0; i < n; ++i) {
            CHECK(cells[addr + i] == 0xff);
            cells[addr + i] &= src[i];
        }
        if (corrupt_next) cells[addr] ^= 1;
        writable = corrupt_next = false;
        busy = 1;
    } else return false;
    return true;
}

static void storage_checks() {
    Config c;
    Flight f{};
    Compass mag{10, 15, 20, true};
    auto advance = [&](int count) {
        for (int i = 0; i < count; ++i) {
            ++f.now;
            store_service(&f, &mag);
        }
    };
    mock::absent = true;
    store_open(&c);
    CHECK(store_fault() && !store_loaded() && config_valid(&c));
    mock::absent = false;
    store_open(&c);
    CHECK(!store_fault() && !store_loaded() && !store_count());
    c.left_us = 1512;
    CHECK(store_save(&c, f.now));
    CHECK(!store_save(&c, f.now));
    advance(10);
    CHECK(!store_busy() && !store_fault());
    store_open(&c);
    CHECK(store_loaded() && c.left_us == 1512);
    c.left_us = 1520;
    CHECK(store_save(&c, f.now));
    // Power cut after erasing the inactive sector, before programming it.
    mock::busy = 0;
    store_open(&c);
    CHECK(store_loaded() && c.left_us == 1512);
    c.left_us = 1518;
    mock::corrupt_next = true;
    CHECK(store_save(&c, f.now));
    advance(10);
    CHECK(store_fault());
    store_open(&c);
    CHECK(c.left_us == 1512 && store_loaded());
    CHECK(store_recovery() && !store_approved());
    c.left_us = 1522;
    CHECK(store_save(&c, f.now));
    advance(10);
    store_open(&c);
    CHECK(c.left_us == 1522);
    f.state = ARMED;
    f.mode = STABILIZE;
    f.battery_v = 12.25f;
    f.out.esc_us = 1445;
    advance(741); // a page program has just started
    CHECK(store_busy());
    f.state = FAILSAFE;
    f.flags = f.trip = BAD_RC;
    f.out.esc_us = 1000;
    advance(1);
    f.flags = 0; // the fault itself has cleared before the flash becomes ready
    advance(10);
    CHECK(store_count() == 76 && !store_fault());
    LogRecord record{};
    CHECK(store_read(0, &record) && record.esc_us == 1445 && record.battery_mv == 12250);
    CHECK(record.mag_z == 20 && record.state == ARMED);
    CHECK(store_read(75, &record) && record.state == FAILSAFE && record.flags == BAD_RC);
    mock::cells[8192] ^= 1;
    CHECK(!store_read(0, &record));
    mock::cells[8192 + 76*64 + 4] = 0x00; // partly programmed next record
    store_open(&c);
    CHECK(store_count() == 77 && !store_read(76, &record));
    CHECK(store_erase_logs(f.now));
    advance(20);
    store_open(&c);
    CHECK(!store_fault() && store_count() == 0 && c.left_us == 1522);
    // Settings carry the IMU places. A slot written under the schema before this one
    // (the image for another layout of the board) is not loaded although its
    // checksum is right: the defaults of board.h apply until settings are saved again.
    auto crc32 = [](const uint8_t *bytes, size_t length) {
        uint32_t crc = ~0u;
        while (length--) {
            crc ^= *bytes++;
            for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
        }
        return ~crc;
    };
    const size_t crc_at = 2*sizeof(uint32_t) + sizeof(Config);  // schema, generation, settings, checksum
    int rewritten = 0;
    for (uint32_t slot = 0; slot < 2; ++slot) {
        uint8_t *s = mock::cells.data() + slot*4096;
        uint32_t schema, stored;
        std::memcpy(&schema, s, 4);
        std::memcpy(&stored, s + crc_at, 4);
        if (stored != crc32(s, crc_at)) continue;  // blank or torn
        --schema;
        std::memcpy(s, &schema, 4);
        stored = crc32(s, crc_at);
        std::memcpy(s + crc_at, &stored, 4);
        ++rewritten;
    }
    CHECK(rewritten >= 1);
    store_open(&c);
    CHECK(!store_fault() && !store_loaded() && c.left_us == 1500);
    CHECK(c.imu1_x_um == B3_IMU1_X_UM && c.imu2_x_um == B3_IMU2_X_UM);
    std::puts("PASS NOR program/erase, settings rollback, CRC rejection, older schema refused, restart, "
              "100 Hz logs and last fault");
}


namespace sensors {
static std::array<uint8_t, 256> icm{}, icm_bank1{}, bmi{}, dps{}, compass{};
static unsigned uploaded = 0, strangers = 0;
static bool connected = true;
}

extern "C" void delay_us(uint32_t) {}

extern "C" bool spi_io(Chip chip, const uint8_t *prefix, unsigned prefix_size,
                       const void *tx, void *rx, size_t n) {
    using namespace sensors;
    CHECK(chip == CHIP_ICM || chip == CHIP_BMI);
    auto src = static_cast<const uint8_t *>(tx);
    unsigned reg = *prefix & 0x7f;
    // ICM-42688-P: REG_BANK_SEL (0x76) is seen from every bank; bank 1 holds INTF_CONFIG5.
    CHECK((icm[0x76] & 7) <= 1);
    bool bank1 = chip == CHIP_ICM && reg != 0x76 && (icm[0x76] & 7) == 1;
    auto &registers = chip == CHIP_BMI ? bmi : bank1 ? icm_bank1 : icm;
    if (!connected) return false;
    if (*prefix & 0x80) {
        CHECK(prefix_size == (chip == CHIP_ICM ? 1u : 2u) && !tx && rx);
        CHECK(reg + n <= registers.size());
        std::memcpy(rx, &registers[reg], n);
        if (chip == CHIP_ICM && !bank1 && reg == 0x2d) icm[0x2d] = 0;
        if (chip == CHIP_BMI && reg == 0x0c) bmi[0x03] = 0x10;
        return true;
    }
    CHECK(prefix_size == 1 && tx && !rx);
    if (chip == CHIP_BMI && reg == 0x5e) {
        CHECK(uploaded == 2u*(bmi[0x5b] + (bmi[0x5c] << 4)));
        CHECK(bmi[0x7c] == 0 && bmi[0x59] == 0 && n == 32);
        if (uploaded == 0) CHECK(src[0] == 0xc8 && src[1] == 0x2e);
        uploaded += unsigned(n);
    } else {
        CHECK(reg + n <= registers.size());
        std::memcpy(&registers[reg], src, n);
        if (chip == CHIP_ICM && !bank1 && reg == 0x11 && src[0] == 1) icm[0x2d] = 0x10;
        if (chip == CHIP_BMI && reg == 0x59 && src[0] == 1 && uploaded == 8192) bmi[0x21] = 1;
    }
    return true;
}

extern "C" bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *data, unsigned n) {
    using namespace sensors;
    // The board has the barometer at 0x76 (SDO at ground); 0x0d is the optional compass.
    if (addr != 0x76 && addr != 0x0d) {
        ++strangers;
        return false;
    }
    if (!connected) return false;
    auto &registers = addr == 0x76 ? dps : compass;
    CHECK(reg + n <= registers.size());
    std::memcpy(data, &registers[reg], n);
    return true;
}

extern "C" bool i2c_write(uint8_t addr, uint8_t reg, uint8_t b) {
    using namespace sensors;
    if (addr != 0x76 && addr != 0x0d) {
        ++strangers;
        return false;
    }
    (addr == 0x76 ? dps : compass)[reg] = b;
    return true;
}

static void driver_checks() {
    using namespace sensors;
    Config cfg;
    config_defaults(&cfg);
    cfg.qmc5883l = 1;
    icm[0x75] = 0x47;
    bmi[0] = 0x24;
    bmi[0x7c] = 1;
    dps[0x0d] = 0x10;
    dps[0x08] = 0xc0;
    dps[0x13] = 0x18;
    dps[0x14] = 0x6a;
    dps[0x17] = 1;
    dps[0x28] = 0x80;
    compass[0x0d] = 0xff;
    sensors_init(&cfg);
    CHECK(sensors_present() == 0x0f && uploaded == 8192);
    CHECK(icm[0x4e] == 15 && icm[0x4f] == 6 && icm[0x50] == 6);
    CHECK(icm[0x65] == 8 && (icm[0x64] & 0x10) == 0);
    // Board: U2 pin 9 is grounded -> FSYNC input (bank 1, 0x7b = 01x) and back to
    // bank 0; INT1 push-pull, active high on PC4; the INT2 bits stay open drain.
    CHECK(icm[0x76] == 0 && icm_bank1[0x7b] == 0x02 && icm[0x14] == 0x03);
    CHECK(bmi[0x41] == 3 && bmi[0x43] == 0 && bmi[0x7d] == 14);
    // Board: U3 INT1 drives PC5 (push-pull, active high, data ready); INT2 is open.
    CHECK(bmi[0x53] == 0x0a && bmi[0x58] == 0x04 && bmi[0x54] == 0 && bmi[0x55] == 0);
    CHECK(strangers == 0);  // nothing but 0x76 and the enabled compass was addressed
    CHECK(dps[0x06] == 0x52 && dps[0x07] == 0xb1 && dps[0x08] == 7 && dps[0x62] == 2);
    CHECK(compass[0x09] == 5);
    Inputs in{};
    Compass mag{};
    icm[0x2d] = 8;
    icm[0x23] = 8;    // acceleration +2048 Z, big endian
    icm[0x25] = 0xc0; // angular speed -16384 X
    bmi[0x03] = 0xd0;
    bmi[0x11] = 8;    // same raw data, little endian
    bmi[0x13] = 0xc0;
    dps[0x08] = 0xf7;
    sensors_read(&in, &mag, 4);
    for (const auto &imu : in.imu) {
        CHECK(imu.fresh && std::abs(imu.accel.z - B3_G) < 1e-6f);
        CHECK(std::abs(imu.gyro.x + 17.45329252) < 1e-4);
    }
    CHECK(in.new_pressure && in.pressure_pa == 100000);
    compass[6] = 1;
    compass[1] = 0xff;
    sensors_read(&in, &mag, 21);
    CHECK(!in.imu[0].fresh && !in.imu[1].fresh && !in.new_pressure);
    CHECK(mag.valid && mag.x == -256);
    icm[0x2d] = bmi[3] = 0xff;
    sensors_read(&in, &mag, 22);
    CHECK(!in.imu[0].fresh && !in.imu[1].fresh);
    connected = false;
    sensors_init(&cfg);
    CHECK(sensors_present() == 0);
    std::puts("PASS simulated register buses: WHO_AM_I, Bosch image sequence, interrupt pins, bank select, "
              "DRDY, signed data, barometer at 0x76 only, loss");
}

static double from_pulse(const Config &c, bool right, int pulse) {
    int neutral = right ? c.right_us : c.left_us;
    int span = right ? c.right_span : c.left_span;
    bool reversed = right ? c.right_reverse : c.left_reverse;
    return (pulse - neutral)*(reversed ? -1.0 : 1.0)*B3_THROW/span;
}

// Each IMU has its own lever arm. The board gets an angular velocity that grows at
// a constant angular acceleration about an oblique axis, while the centre of gravity
// itself feels gravity only. At its own place each chip then feels gravity plus the
// tangential and centripetal acceleration of that place, and the firmware has to
// take exactly those away again. From the CG to the centre of the board as in
// control.c (kCgToBoard), from the centre to each chip as in board.h.
// `believed_shift_um` moves the place the firmware believes IMU 2 has.
// Returns the largest error (m/s^2) left in the two estimates of the force at the CG.
static float spin_residue(int32_t believed_shift_um) {
    Rig r;
    r.f.cfg.imu2_x_um += believed_shift_um;
    r.wait(2200);
    CHECK(r.f.calibrated);
    const sim::Vec3 arm[2] = {
        kCgToBoard + sim::Vec3{B3_IMU1_X_UM, B3_IMU1_Y_UM, B3_IMU1_Z_UM}*1e-6,
        kCgToBoard + sim::Vec3{B3_IMU2_X_UM, B3_IMU2_Y_UM, B3_IMU2_Z_UM}*1e-6};
    const sim::Vec3 alpha{8, -6, 20};  // rad/s^2
    for (int i = 1; i <= 300; ++i) {
        const sim::Vec3 omega = alpha*(i*0.001);  // ends at (2.4, -1.8, 6.0) rad/s
        for (int j = 0; j < 2; ++j) {
            const sim::Vec3 felt = sim::Vec3{0, 0, B3_G} + sim::cross(alpha, arm[j])
                                 + sim::cross(omega, sim::cross(omega, arm[j]));
            r.in.imu[j].accel = chip_axes(j, as_vec(felt));
            r.in.imu[j].gyro = chip_axes(j, as_vec(omega + kGyroBias[j]));
        }
        r.tick();
    }
    float worst = 0;
    for (int j = 0; j < 2; ++j) {
        const V3 a = r.f.imu[j].acc;
        worst = std::max({worst, std::abs(a.x), std::abs(a.y), std::abs(a.z - B3_G)});
    }
    return worst;
}

static void board_checks() {
    // The defaults are the placement that board.h states (`build.py pcb` compares
    // that header with the KiCad files); nothing on the way rounds or swaps them.
    Config c;
    config_defaults(&c);
    CHECK(c.imu1_quarters == B3_IMU1_QUARTERS && c.imu2_quarters == B3_IMU2_QUARTERS);
    CHECK(c.imu1_x_um == B3_IMU1_X_UM && c.imu1_y_um == B3_IMU1_Y_UM && c.imu1_z_um == B3_IMU1_Z_UM);
    CHECK(c.imu2_x_um == B3_IMU2_X_UM && c.imu2_y_um == B3_IMU2_Y_UM && c.imu2_z_um == B3_IMU2_Z_UM);
    CHECK(config_valid(&c));
    // With those places the lever arms cancel; a place believed 1 mm off does not.
    const float matched = spin_residue(0), shifted = spin_residue(1000);
    std::printf("lever arms: %.5f m/s2 left with the places of board.h, %.5f m/s2 with IMU 2 believed 1 mm off\n",
                matched, shifted);
    CHECK(matched < 0.002f && shifted > 0.02f);
    // BMI270 on this footprint: chip X points to the left of the aircraft and chip
    // Y aft. The ICM-42688-P lies along the board axes.
    V3 forward = chip_axes(1, {1, 0, 0}), left = chip_axes(1, {0, 1, 0}), same = chip_axes(0, {1, 2, 3});
    CHECK(forward.x == 0 && forward.y == -1 && forward.z == 0);
    CHECK(left.x == 1 && left.y == 0 && left.z == 0);
    CHECK(same.x == 1 && same.y == 2 && same.z == 3);
    {
        // Nose 0.20 rad up and right wing 0.10 rad down: each chip reports gravity in
        // its own axes and the estimator has to find one attitude from the two.
        Rig r(0.20, 0.10);
        r.wait(2200);
        CHECK(r.f.calibrated && r.f.arm_ready);
        CHECK(std::abs(r.f.pitch - 0.20f) < 0.005f && std::abs(r.f.roll - 0.10f) < 0.005f);
        V3 a = r.f.imu[0].acc, b = r.f.imu[1].acc;
        CHECK(std::abs(a.x - b.x) < 2e-3f && std::abs(a.y - b.y) < 2e-3f && std::abs(a.z - b.z) < 2e-3f);
        CHECK(a.x > 1.9f && a.y > 0.9f);  // nose up reads +x, right wing down reads +y
        // A roll rate to the right, seen by both chips, is one body rate about +x.
        for (int j = 0; j < 2; ++j)
            r.in.imu[j].gyro = chip_axes(j, as_vec(kGyroBias[j] + sim::Vec3{0.3, 0, 0}));
        r.wait(2);
        CHECK(std::abs(r.f.rate.x - 0.3f) < 1e-3f && std::abs(r.f.rate.y) < 1e-3f);
        CHECK(std::abs(r.f.rate.z) < 1e-3f && r.f.mismatch_ms == 0);
    }
    {
        // The setting from before the layout was known (both chips taken as aligned)
        // does not get through a tilted start: the two gravity vectors differ.
        Rig r(0.20, 0.10);
        r.f.cfg.imu2_quarters = 0;
        r.wait(4000);
        CHECK(!r.f.calibrated && !r.f.arm_ready);
    }
    std::puts("PASS board mounting (" B3_BOARD_NAME "): defaults from board.h, chip-to-board axes and lever arm "
              "of each IMU, a wrong quarter turn is refused when tilted");
}

enum class Case { Hold, Maneuver, Cruise, Left, Longer };

static void simulate(const char *path, bool verbose, Case scenario, std::ofstream &trace) {
    const bool left_turn = scenario == Case::Left;
    const bool longer = scenario == Case::Longer;
    const bool turn = scenario == Case::Maneuver || left_turn;
    const bool cruise = scenario == Case::Cruise;
    const char *label = left_turn ? "left-climb-failover" : turn ? "right-climb-failover" :
                        cruise ? "stabilize-no-baro" : longer ? "hold-half-pack" : "hold";
    sim::Airframe a = sim::loadAirframe(path);
    CHECK(a.name == "bird3");
    auto &drive = a.drive.params;
    CHECK(a.controls.size() == 2 && a.controls[0].roll_gain == -1 && a.controls[1].roll_gain == 1);
    CHECK(a.controls[0].up_sign == -1 && a.controls[1].up_sign == -1);
    CHECK(!drive.prescribed && drive.battery.enabled && drive.battery.cells == 3);
    CHECK(a.controls[0].pitch_gain == 1 && a.controls[1].pitch_gain == 1);
    CHECK(a.controls[0].yaw_gain == 0 && a.controls[1].yaw_gain == 0);
    // The aircraft constants of the firmware belong to one version of the aircraft
    // data. List every value that differs, then stop: a flight against another
    // aircraft would prove nothing about this firmware.
    const sim::Vec3 cg_to_board = kBoardCentre - a.centreOfMass();
    const struct {
        const char *what;
        double model, firmware, tolerance;
    } aircraft[] = {
        {"controller.pitch.trim_setpoint [rad] (B3_PITCH_TRIM)", a.controller.pitch.trim_setpoint, B3_PITCH_TRIM, 1e-6},
        {"controller.pitch.trim_deflection [rad] (B3_ELEVATOR_TRIM)", a.controller.pitch.trim_deflection, B3_ELEVATOR_TRIM, 1e-6},
        {"controller.height.trim_frequency [Hz] (B3_TRIM_HZ)", a.controller.height.trim_frequency, B3_TRIM_HZ, 1e-5},
        {"drive.speed.max_frequency [Hz] (B3_MAX_HZ)", drive.speed.max_frequency, B3_MAX_HZ, 1e-9},
        {"mass [kg]", a.totalMass(), B3_MASS_KG, 1e-6},
        {"controller.pitch.speed_reference [m/s]", a.controller.pitch.speed_reference, B3_DESIGN_MPS, 1e-9},
        {"drive.speed.frequency_slew [Hz/s]", drive.speed.frequency_slew, B3_BEAT_SLEW, 1e-6},
        {"drive.motor.gear_ratio", drive.motor.gear_ratio, B3_GEAR_RATIO, 1e-9},
        {"drive.motor.torque_constant [N m/A]", drive.motor.torque_constant, B3_MOTOR_KE, 1e-12},
        {"drive.motor.winding_resistance [ohm]", drive.motor.winding_resistance, B3_MOTOR_OHM, 1e-7},
        {"drive.motor.no_load_current [A]", drive.motor.no_load_current, B3_MOTOR_IDLE_A, 1e-7},
        {"drive.motor.current_limit [A]", drive.motor.current_limit, B3_MOTOR_LIMIT_A, 1e-6},
        {"left elevon servo.slew_rate [rad/s]", a.controls[0].servo.slew_rate, B3_SERVO_SLEW, 2e-7},
        {"right elevon servo.slew_rate [rad/s]", a.controls[1].servo.slew_rate, B3_SERVO_SLEW, 2e-7},
        {"left elevon travel [rad]", a.controls[0].limit, B3_THROW, 1e-7},
        {"right elevon travel [rad]", a.controls[1].limit, B3_THROW, 1e-7},
        {"centre of gravity to board centre, x [m] (control.c)", cg_to_board.x, kCgToBoard.x, 2e-6},
        {"centre of gravity to board centre, y [m] (control.c)", cg_to_board.y, kCgToBoard.y, 2e-6},
        {"centre of gravity to board centre, z [m] (control.c)", cg_to_board.z, kCgToBoard.z, 2e-6},
    };
    int differing = 0;
    for (const auto &row : aircraft) {
        if (std::abs(row.model - row.firmware) <= row.tolerance) continue;
        std::fprintf(stderr, "aircraft data: %s is %.9g, the firmware was derived with %.9g\n",
                     row.what, row.model, row.firmware);
        ++differing;
    }
    if (differing) {
        std::fprintf(stderr, "aircraft data: total mass %.1f g\n", a.totalMass()*1000);
        throw std::runtime_error(std::string("the aircraft data in ") + path + " is not the version this firmware "
                                 "was derived from (" + std::to_string(differing) + " values differ): no flight was simulated");
    }
    // No ideal tachometer in the hardware: switch off the SIM speed servo. With
    // Kp=Ki=0 the existing motor model takes k_e * gear * 2pi * input volts.
    // Invert that term, so the real input is the ESC pulse times the simulated
    // terminal voltage. Crank inertia, current limit, air load, battery, wing transmission,
    // spring torques, elevon actuator dynamics and the wake all stay in the loop.
    double v_per_hz = 2*sim::kPi*drive.motor.torque_constant*drive.motor.gear_ratio;
    drive.speed.kp = drive.speed.ki = drive.speed.frequency_slew = 0;
    drive.speed.max_frequency = 20;
    drive.speed.min_frequency = 0;
    a.controller.ground_cutoff = false;
    // Additional trials: reverse the bank step, and vary supply and baro phase.
    // The original right-turn, cruise and hold scenarios use the airframe defaults.
    if (left_turn) drive.battery.initial_charge = 0.45;
    if (longer) drive.battery.initial_charge = 0.50;
    const double phase = (left_turn || longer) ? 1.2 : 0;
    sim::FlightSim plant(a);
    plant.start();
    sim::PilotCommand demand{};
    demand.direct = true;
    Rig rig(a.launch.start_pitch_up);
    Flight &f = rig.f;
    rig.arm();
    rig.channels[2] = trim_channel();
    sim::Vec3 previous_v{}, previous_omega{};
    // Centre of the board in the simulator's body frame (mid-plane), and the place
    // of each sensor on the board (board.h). Board axes are body axes: +x nose, +y left.
    const sim::Vec3 place[2] = {
        kBoardCentre + sim::Vec3{B3_IMU1_X_UM, B3_IMU1_Y_UM, B3_IMU1_Z_UM}*1e-6,
        kBoardCentre + sim::Vec3{B3_IMU2_X_UM, B3_IMU2_Y_UM, B3_IMU2_Z_UM}*1e-6};
    double last_h = plant.state().position.z;
    double peak_roll = 0, max_error = 0, min_height = last_h, held_height = 0;
    double peak_mean_hz = 0, sum_hz = 0, sum_dh2 = 0, last_crank = 0;
    int samples = 0, holds = 0, singles = 0;
    double last_speed = 0;
    double speed_sum = 0, power_sum = 0, current2_sum = 0, peak_i = 0, current_sum = 0;
    double pitch_sum = 0, pwm_sum = 0, demand_sum = 0;
    const int steps = longer ? 60000 : cruise ? 15000 : turn ? 14000 : 30000;
    double signed_bank = 0, peak_beat = 0, z_peak_error = 0;
    const int hold_start = 2500;
    double duty = 0;
    for (int i = 0; i < steps; ++i) {
        const auto &s = plant.state();
        auto attitude = sim::attitudeFromOrientation(s.orientation);
        auto body_rates = s.orientation.inverseRotate(s.angular_velocity);
        // Calculate the specific force at each sensor's own place on the PCB, not an
        // idealized gravity vector: tangential and centripetal acceleration and the
        // launch are included, and each chip reports in its own axes.
        const sim::Vec3 linear = (s.linear_velocity - previous_v)*1000 + sim::Vec3{0,0,B3_G};
        const sim::Vec3 angular = (s.angular_velocity - previous_omega)*1000;
        previous_v = s.linear_velocity;
        previous_omega = s.angular_velocity;
        for (int j = 0; j < 2; ++j) {
            auto &imu = rig.in.imu[j];
            sim::Vec3 world_offset = s.orientation.rotate(place[j]);
            auto acc = linear + sim::cross(angular, world_offset)
                     + sim::cross(s.angular_velocity, sim::cross(s.angular_velocity, world_offset));
            auto sensed = s.orientation.inverseRotate(acc);
            // Different periodic noise in the two measurement chains, plus gyro bias.
            double noise = std::sin(i*(j ? 0.83 : 0.47));
            imu.gyro = chip_axes(j, as_vec(body_rates + kGyroBias[j] + sim::Vec3{noise, -noise, noise}*0.002));
            imu.accel = chip_axes(j, as_vec(sensed + sim::Vec3{noise,noise,-noise}*0.05));
            imu.fresh = !(turn && i >= 6200 && i < 6700 && j == 0);
        }
        if (i != 0) {
            constexpr double lsb = 3.3*11/4095;
            rig.in.battery_v = float(std::round(plant.sample().drive.sample.battery_voltage/lsb)*lsb);
        }
        rig.in.new_pressure = !cruise && (i*32 % 1000) < 32;
        if (rig.in.new_pressure) {
            double flap = plant.sample().drive.sample.crank_angle;
            double h = s.position.z + 0.22*std::sin(flap + phase) + 0.02*std::cos(1.84*i);
            rig.in.pressure_pa = float(101325*std::pow(1 - h/44330, 5.255));
        }
        if (i == hold_start) {
            if (!cruise) rig.channels[5] = 1811;
            held_height = s.position.z;
        }
        if (turn) {
            rig.channels[0] = i >= 4600 && i < 5900 ? (left_turn ? 634 : 1350) : 992;
            rig.channels[1] = i >= 7500 && i < 9000 ? 1320 : 992;
        }
        rig.tick();
        if (f.flags & DEGRADED) ++singles;
        CHECK(f.state == ARMED);
        if (f.mode == ALTITUDE) ++holds;
        // Zero-order holds at the actual PWM frame rates, not 1 kHz actuator updates.
        if (i % 20 == 0) {
            double l = from_pulse(f.cfg, false, f.out.left_us);
            double r = from_pulse(f.cfg, true, f.out.right_us);
            demand.elevator = 0.5*(l + r);
            demand.roll = 0.5*(r - l);
        }
        if (i % 4 == 0) duty = (int(f.out.esc_us) - 1000)*0.001;
        // Recreate the supply used by FlapDrive in this step from the plant's own
        // open-circuit curve and last current. Only the previous ADC reading goes
        // to the firmware; it cannot know terminal voltage in advance.
        const auto &battery = drive.battery;
        const double soc = i ? plant.sample().drive.sample.state_of_charge : battery.initial_charge;
        const double draw = i ? plant.sample().drive.sample.battery_current : 0;
        const double bus = battery.cells*sim::lipoCellVoltage(soc) - draw*battery.internal_resistance;
        demand.frequency = duty*bus/v_per_hz;
        const auto &sample = plant.step(demand);
        double h = sample.body.position.z;
        last_speed = std::hypot(sample.body.linear_velocity.x, sample.body.linear_velocity.y);
        double roll = attitude.roll_right;
        double err = std::max(std::abs(f.pitch - attitude.pitch_up), std::abs(f.roll - roll));
        max_error = std::max(max_error, err);
        peak_roll = std::max(peak_roll, std::abs(roll));
        min_height = std::min(h, min_height);
        const auto &m = sample.drive.sample;
        if (sample.drive.wingbeat_completed && i >= 1500)
            peak_beat = std::max(peak_beat, sample.drive.wingbeat.frequency);
        if (turn && i >= 4600 && i < 6200)
            signed_bank = std::max(signed_bank, left_turn ? -roll : roll);
        if (trace.is_open() && i%20 == 0) {
            // A trace of plant outputs, never inputs to the controller. Sample
            // at the servo frame rate; motor power and current are 1 ms samples.
            trace << label << ',' << sample.time << ',' << h << ',' << last_speed << ','
                  << roll*57.2957795 << ',' << f.roll_ref*57.2957795 << ','
                  << attitude.pitch_up*57.2957795 << ',' << f.pitch_ref*57.2957795 << ','
                  << f.out.hz << ',' << m.crank_angle << ',' << std::lround(1000 + duty*1000) << ','
                  << f.out.left_us << ',' << f.out.right_us << ',' << m.battery_voltage << ','
                  << m.current << ',' << m.electrical_power << ',' << f.flags << '\n';
        }
        peak_i = std::max(peak_i, std::abs(m.current));
        CHECK(std::abs(m.voltage - duty*bus) < 1e-6);
        CHECK(std::abs(m.current) <= drive.motor.current_limit + 1e-6);
        if (i >= 5000) {
            z_peak_error = std::max(z_peak_error, std::abs(h - held_height));
            speed_sum += last_speed;
            power_sum += m.electrical_power;
            current_sum += m.current;
            current2_sum += m.current*m.current;
            pitch_sum += attitude.pitch_up;
            pwm_sum += 1000 + 1000*duty;
            demand_sum += f.out.hz;
            sum_dh2 += (h - held_height)*(h - held_height);
            ++samples;
        }
        if (i % 500 == 499) {
            double mean_hz = (sample.drive.sample.crank_angle - last_crank)/sim::kPi;
            last_crank = sample.drive.sample.crank_angle;
            peak_mean_hz = std::max(peak_mean_hz, mean_hz);
            if (i >= 5000) sum_hz += mean_hz;
            if (verbose) std::printf("%5.1f h%5.2f p%+5.1f r%+5.1f v%5.2f Hz%4.2f (cmd%4.2f beat%4.2f) "
                         "e%+5.1f roll%+5.1f err%4.1f baro%5.2f\n", plant.time(), h,
                         attitude.pitch_up*57.296, roll*57.296, last_speed, mean_hz, f.out.hz,
                         f.beat.hz, demand.elevator*57.296, demand.roll*57.296, err*57.296, f.baro.height);
        }
        last_h = h;
        CHECK(std::isfinite(h) && h > 0 && std::abs(roll) < 0.8 && std::abs(attitude.pitch_up) < 0.75);
    }
    double rms = std::sqrt(sum_dh2/samples);
    std::printf("SIL %s: %ds, min/final z %.3f/%.3f m, final %.2f m/s, avg %.2f Hz, "
                "peak bank %.2f deg, max tilt error %.2f deg, z vs capture RMS %.3f m\n",
                label, steps/1000, min_height, last_h,
                last_speed, sum_hz*500/samples, peak_roll*57.296, max_error*57.296, rms);
    std::printf("  from 5 s: speed %.3f m/s, demand %.3f Hz, ESC %.1f us, pitch %.3f deg, "
                "drive %.3f W, winding mean/RMS %.3f/%.3f A, full-run peak %.2f A\n",
                speed_sum/samples, demand_sum/samples, pwm_sum/samples, pitch_sum/samples*57.296,
                power_sum/samples, current_sum/samples, std::sqrt(current2_sum/samples), peak_i);
    CHECK(cruise ? holds == 0 : holds >= steps - hold_start - 5);
    std::printf("  capture %.3f m, final change %+.3f m, peak offset after 5 s %.3f m, "
                "peak completed beat after 1.5 s %.3f Hz, degraded %d ms\n",
                held_height, last_h - held_height, z_peak_error, peak_beat, singles);
    CHECK(peak_mean_hz <= B3_MAX_HZ && peak_beat > 0 && peak_beat <= B3_MAX_HZ);
    CHECK(last_speed > 6 && last_speed < 13 && max_error < 0.05 && min_height > 0.5);
    if (turn) {
        CHECK(singles >= 490 && singles <= 500 && signed_bank > 0.06 && peak_roll < 0.5);
        CHECK(last_h > held_height + 0.25 && std::abs(f.roll) < 0.05f);
    } else {
        CHECK(rms < 0.15 && z_peak_error < 0.25 && peak_roll < 0.08);
        CHECK(std::abs(speed_sum/samples - B3_DESIGN_MPS) < 0.20);
        CHECK(std::abs(sum_hz*500/samples - B3_TRIM_HZ) < 0.15);
        if (!cruise) CHECK(rms < 0.10);
    }
}

static void fault_regressions() {
    for (float rate : {-0.20f, 30.0f}) {
        Rig r;
        r.arm();
        r.channels[2] = trim_channel();
        r.wait(1600);
        r.in.imu[0].gyro.y += rate;
        r.wait(rate > 1 ? 24 : 120);
        CHECK(r.f.state == FAILSAFE && (r.f.trip & IMU_MISMATCH));
        CHECK(!r.f.calibrated && std::abs(r.f.pitch) < 0.03f);
    }
    for (float roll : {0.7854f, 1.5708f, 3.14159f}) {
        for (bool saturated : {false,true}) {
            Rig r;
            r.wait(2200);
            CHECK(r.f.arm_ready);
            for (auto &u : r.in.imu) {
                u.fresh = saturated;
                u.accel.z = 200;
            }
            r.wait(1000);
            CHECK(!r.f.arm_ready && !r.f.calibrated);
            for (int j = 0; j < 2; ++j) {
                r.in.imu[j].fresh = true;
                r.in.imu[j].accel = chip_axes(j,{0,B3_G*std::sin(roll),B3_G*std::cos(roll)});
            }
            r.wait(2200);
            r.channels[4] = 1811;
            r.wait(10);
            CHECK(!r.f.calibrated && !r.f.arm_ready && r.f.state != ARMED);
            r.channels[4] = 172;
            for (auto &u : r.in.imu) u.accel = {0,0,B3_G};
            r.wait(1800);
            CHECK(!r.f.arm_ready);
            r.wait(350);
            CHECK(r.f.arm_ready);
        }
    }
    {
        Rig r;
        r.arm();
        // Known 600 us relative phase. Equal angular motion sampled at different times.
        for (int k = 0; k < 800; ++k) {
            for (int j = 0; j < 2; ++j) {
                auto &imu = r.in.imu[j];
                imu.timed = true;
                imu.sample_us = r.ms*1000u - 600u*j;
                double phase = std::max(0.0, k*0.001-0.0006*j);
                double rate = 2.0*std::sin(2*sim::kPi*65*phase);
                imu.gyro = chip_axes(j,as_vec(kGyroBias[j]+sim::Vec3{rate,0,0}));
            }
            r.tick();
        }
        CHECK(r.f.state == ARMED && r.f.mismatch_ms < 3);
    }
    for (double pitch : {0.0, 0.174533}) {
        Rig r(pitch);
        r.arm();
        r.wait(10000);
        CHECK(!r.f.running && r.f.pitch_i == 0 && std::abs(r.f.out.left_rad - B3_ELEVATOR_TRIM) < 1e-5f);
        r.channels[2] = trim_channel();
        r.wait(100);
        CHECK(r.f.running && r.ms-r.f.release_ms <= 101);
        r.channels[2] = 172;
        r.wait(10);
        CHECK(r.f.running && r.f.out.esc_us == B3_MIN_PWM);
    }
    for (uint16_t pilot : {uint16_t(270),uint16_t(1811)}) {
        Rig r;
        r.arm();
        r.channels[2] = trim_channel();
        for (int k=0;k<2300;++k) {
            r.in.new_pressure = k%31==0;
            r.in.pressure_pa = 101325 + 1.0f*std::sin(k*0.03f);
            r.tick();
        }
        r.channels[5]=1811;
        r.wait(15);
        CHECK(r.f.mode==ALTITUDE);
        float previous = r.f.out.hz;
        r.channels[2]=pilot;
        r.in.pressure_pa = 101295;
        r.in.new_pressure = true;
        r.wait(10);
        CHECK(!r.f.baro.fresh && r.f.takeover && r.f.hold_blocked && r.f.mode==STABILIZE);
        CHECK(std::abs(previous-r.f.out.hz) <= 0.061f);
        r.channels[2] = 172;
        r.wait(5);
        CHECK(r.f.out.esc_us == B3_MIN_PWM);
    }
    {
        Rig r;
        CHECK(!config_set(&r.f.cfg,"gps_assist",1));
        r.f.cfg.esc_max_us=1200;
        r.arm();
        r.channels[2]=1811;
        r.in.new_pressure = true;
        r.in.pressure_pa=101325;
        r.wait(1500);
        r.channels[5]=1811;
        r.wait(30);
        CHECK(r.f.limited && r.f.mode!=ALTITUDE && r.f.out.hz<=r.f.achievable_hz);
        r.wait(1600);
        CHECK(!r.f.baro.fresh); // repeated identical pressure cannot support hold
    }
    std::puts("PASS v4 bias / gyro spike / dropout / inverted return / timing skew / prelaunch / pressure step / ESC cap");
}

int main(int argc, char **argv) {
    try {
        CHECK(argc >= 2);
        fault_regressions();
        flight_checks();
        wire_checks();
        storage_checks();
        driver_checks();
        board_checks();
        bool verbose = false;
        std::ofstream trace;
        for (int i = 2; i < argc; ++i) {
            std::string option = argv[i];
            if (option == "-v") verbose = true;
            else if (option == "--trace" && i + 1 < argc) {
                trace.open(argv[++i]);
                CHECK(trace.is_open());
                trace << std::setprecision(10)
                      << "case,time_s,z_m,speed_m_s,bank_deg,bank_sp_deg,pitch_deg,pitch_sp_deg,"
                         "cmd_hz,crank_rad,esc_us,left_us,right_us,battery_V,motor_A,motor_W,flags\n";
            } else throw std::runtime_error("unknown test option: " + option);
        }
        for (Case scenario : {Case::Hold, Case::Maneuver, Case::Cruise, Case::Left, Case::Longer})
            simulate(argv[1], verbose, scenario, trace);
        if (trace.is_open()) {
            trace.close();
            CHECK(!trace.fail());
        }
        std::puts("All bird3 firmware checks passed");
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
