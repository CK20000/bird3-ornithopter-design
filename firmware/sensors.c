// SPDX-License-Identifier: Apache-2.0
// ICM-42688-P (SPI1), BMI270 (SPI2), DPS310 and optional QMC5883L (I2C1), as wired on
// bird3_fc 0.1: register choices that depend on the board are marked "Board:".
#include "platform.h"

static const uint8_t bmi_init[] = {
#include "bmi270_config.inc"
};
_Static_assert(sizeof(bmi_init) == 8192, "BMI270: complete Bosch configuration required");

enum { HAVE_ICM = 1, HAVE_BMI = 2, HAVE_DPS = 4, HAVE_MAG = 8 };
static uint8_t devices;
static DpsCal calibration;
static bool have_temperature;

static bool write_reg(Chip chip, uint8_t reg, uint8_t value) {
    bool ok = spi_io(chip, &reg, 1, &value, NULL, 1);
    // Longest BMI write spacing during transition out of advanced power save.
    delay_us(chip == CHIP_BMI ? 500 : 10);
    return ok;
}

static bool read_regs(Chip chip, uint8_t reg, uint8_t *dest, unsigned n) {
    uint8_t prefix[] = {(uint8_t)(reg | 0x80), 0};
    // Bosch sends a dummy byte AFTER the address. ICM starts data immediately.
    bool ok = spi_io(chip, prefix, chip == CHIP_BMI ? 2 : 1, NULL, dest, n);
    if (chip == CHIP_BMI) delay_us(3); // Bosch minimum interval between normal-mode accesses
    return ok;
}

static bool equals(Chip chip, uint8_t reg, uint8_t mask, uint8_t expected) {
    uint8_t value;
    return read_regs(chip, reg, &value, 1) && (value & mask) == expected;
}

static bool icm_start(void) {
    if (!equals(CHIP_ICM, 0x75, 0xff, 0x47) || !write_reg(CHIP_ICM, 0x11, 0x01)) return false;
    delay_us(5000);
    if (!equals(CHIP_ICM, 0x2d, 0x10, 0x10) || !equals(CHIP_ICM, 0x75, 0xff, 0x47)) return false;
#if B3_ICM_PIN9_GROUNDED
    // Board: pin 9 (INT2 / FSYNC / CLKIN) is soldered to ground. Make it the FSYNC
    // input (bank 1, INTF_CONFIG5 = 01) so that the chip can never drive it, then
    // return to bank 0 and prove it with WHO_AM_I.
    if (!write_reg(CHIP_ICM, 0x76, 1) || !write_reg(CHIP_ICM, 0x7b, 0x02) ||
        !equals(CHIP_ICM, 0x7b, 0x06, 0x02) || !write_reg(CHIP_ICM, 0x76, 0) ||
        !equals(CHIP_ICM, 0x76, 0x07, 0) || !equals(CHIP_ICM, 0x75, 0xff, 0x47)) return false;
#endif
    // Register bank 0, big endian data, ±2000 deg/s and ±16 g at 1 kHz.
    // Board: INT1 goes to PC4 without a pull resistor, so it is push-pull, active
    // high, pulsed (0x03). The INT2 bits stay 0: open drain, it can only pull low.
    if (!write_reg(CHIP_ICM, 0x14, 0x03) ||
        !write_reg(CHIP_ICM, 0x4f, 0x06) || !write_reg(CHIP_ICM, 0x50, 0x06) ||
        !write_reg(CHIP_ICM, 0x52, 0x33) ||  // both UI low-pass filters: 1 kHz / 8 = 125 Hz
        !write_reg(CHIP_ICM, 0x64, 0x00) ||  // INT_ASYNC_RESET must be cleared
        !write_reg(CHIP_ICM, 0x65, 0x08) ||  // data ready: status bit and a pulse on INT1
        !write_reg(CHIP_ICM, 0x4e, 0x0f)) return false;
    delay_us(50000);
    return equals(CHIP_ICM, 0x4e, 0x0f, 0x0f) && equals(CHIP_ICM, 0x4f, 0xef, 6) &&
           equals(CHIP_ICM, 0x50, 0xef, 6) && equals(CHIP_ICM, 0x14, 0x3f, 0x03);
}

static bool bmi_start(void) {
    uint8_t discard;
    // The first read selects SPI, including after a software reset.
    read_regs(CHIP_BMI, 0x00, &discard, 1);
    delay_us(1000);
    if (!equals(CHIP_BMI, 0x00, 0xff, 0x24) || !write_reg(CHIP_BMI, 0x7e, 0xb6)) return false;
    delay_us(5000);
    read_regs(CHIP_BMI, 0x00, &discard, 1);
    delay_us(1000);
    if (!equals(CHIP_BMI, 0x00, 0xff, 0x24) || !write_reg(CHIP_BMI, 0x7c, 0x00) ||
        !write_reg(CHIP_BMI, 0x59, 0)) return false;
    // INIT_ADDR is word-addressed and split at bit 4. Use bounded bursts.
    for (unsigned i = 0; i < sizeof(bmi_init); i += 32) {
        uint8_t reg = 0x5b, data = 0x5e;
        uint8_t word[2] = {(uint8_t)((i >> 1) & 15), (uint8_t)(i >> 5)};
        if (!spi_io(CHIP_BMI, &reg, 1, word, NULL, 2)) return false;
        delay_us(4);
        if (!spi_io(CHIP_BMI, &data, 1, bmi_init + i, NULL, 32)) return false;
        delay_us(4);
    }
    if (!write_reg(CHIP_BMI, 0x59, 1)) return false;
    delay_us(150000);
    // BMI270 has 800/1600 Hz, NOT a 1000 Hz ODR. Use performance mode at
    // 1600 Hz and poll the latest complete pair each millisecond.
    if (!equals(CHIP_BMI, 0x21, 0x0f, 1) || !write_reg(CHIP_BMI, 0x40, 0xac) ||
        !write_reg(CHIP_BMI, 0x41, 0x03) || !write_reg(CHIP_BMI, 0x42, 0xec) ||
        !write_reg(CHIP_BMI, 0x43, 0x00) ||
        // Board: INT1 goes to PC5 without a pull resistor: output on, push-pull,
        // active high (0x0a), data ready mapped to INT1 only (0x04), not latched.
        // INT2, OCSB, OSDO, ASDx and ASCx are open on the board and stay off.
        !write_reg(CHIP_BMI, 0x53, 0x0a) || !write_reg(CHIP_BMI, 0x58, 0x04) ||
        !write_reg(CHIP_BMI, 0x7d, 0x0e)) return false;
    delay_us(85000);
    return equals(CHIP_BMI, 0x7d, 0x07, 0x06) && equals(CHIP_BMI, 0x40, 0xff, 0xac) &&
           equals(CHIP_BMI, 0x42, 0xff, 0xec) && equals(CHIP_BMI, 0x02, 0x1f, 0) &&
           equals(CHIP_BMI, 0x53, 0x1e, 0x0a) && equals(CHIP_BMI, 0x58, 0xff, 0x04);
}

static int16_t word16(const uint8_t *p, bool le) {
    return (int16_t)(le ? (p[1] << 8) | p[0] : (p[0] << 8) | p[1]);
}

static V3 vector(const uint8_t *p, bool le, float scale) {
    return (V3){scale*word16(p, le), scale*word16(p + 2, le), scale*word16(p + 4, le)};
}

static void sample_imu(Imu *s, Chip chip) {
    const bool bmi = chip == CHIP_BMI;
    uint8_t data[12];
    // STATUS=0xff (floating MISO) is not valid data-ready. Reading the sample
    // consumes DRDY, so an absent or stalled part cannot keep refreshing age.
    if (!(bmi ? equals(chip, 0x03, 0xc1, 0xc0) : equals(chip, 0x2d, 0x18, 0x08))) return;
    if (!read_regs(chip, bmi ? 0x0c : 0x1f, data, sizeof(data))) return;
    bool same = true;
    for (unsigned i = 1; i < sizeof(data); ++i) if (data[i] != data[0]) same = false;
    if (same && (data[0] == 0 || data[0] == 0xff)) return;
    s->accel = vector(data, bmi, B3_G/2048);
    s->gyro = vector(data + 6, bmi, (2000.0f/32768)*(B3_PI/180));
    s->fresh = true;
}

static bool dps_begin(void) {
    // Board: SDO of U4 is at ground, CSB at the sensor supply: I2C address 0x76 only.
    // 0x77 is left to whatever the GPS lead brings onto the shared bus.
    const uint8_t addr = B3_DPS310_ADDRESS;
    uint8_t id, status, source, workaround, c[18];
    if (!i2c_read(addr, 0x0d, &id, 1) || (id >> 4) != 1) return false;
    if (!i2c_write(addr, 0x0c, 0x89)) return false;
    delay_us(60000);
    if (!i2c_read(addr, 0x08, &status, 1) || (status & 0xc0) != 0xc0 ||
        !i2c_read(addr, 0x28, &source, 1) || !i2c_read(addr, 0x32, &workaround, 1)) return false;
    if (!(workaround & 2)) {
        // Infineon DPS310 early-revision temperature correction.
        if (!i2c_write(addr, 0x0e, 0xa5) || !i2c_write(addr, 0x0f, 0x96) ||
            !i2c_write(addr, 0x62, 2) || !i2c_write(addr, 0x0e, 0) || !i2c_write(addr, 0x0f, 0))
            return false;
    }
    if (!i2c_read(addr, 0x10, c, 6) || !i2c_read(addr, 0x16, c + 6, 6) ||
        !i2c_read(addr, 0x1c, c + 12, 6) || !dps_decode(&calibration, c)) return false;
    if (!i2c_write(addr, 0x08, 0) || !i2c_write(addr, 0x06, 0x52) ||   // pressure 32 Hz, x4
        !i2c_write(addr, 0x07, (source & 0x80) | 0x31) ||              // temp 8 Hz, x2
        !i2c_write(addr, 0x09, 0) || !i2c_write(addr, 0x08, 7)) return false;
    return true;
}

static void read_pressure(Inputs *in) {
    uint8_t status, data[6];
    if (!i2c_read(B3_DPS310_ADDRESS, 0x08, &status, 1) || !(status & 0x10)) return;
    if (status & 0x20) have_temperature = true;
    if (have_temperature && i2c_read(B3_DPS310_ADDRESS, 0, data, 6)) {
        in->pressure_pa = dps_pressure(&calibration, data);
        in->new_pressure = true;
    }
}

static bool compass_begin(void) {
    uint8_t id;
    return i2c_read(0x0d, 0x0d, &id, 1) && id == 0xff &&
           i2c_write(0x0d, 0x0b, 1) && i2c_write(0x0d, 0x09, 0x05);
}

static void read_compass(Compass *mag) {
    uint8_t status, d[6];
    mag->valid = i2c_read(0x0d, 0x06, &status, 1) && (status & 3) == 1 &&
                 i2c_read(0x0d, 0x00, d, 6);
    if (mag->valid) {
        mag->x = word16(d, true);
        mag->y = word16(d + 2, true);
        mag->z = word16(d + 4, true);
    }
}

void sensors_init(const Config *cfg) {
    devices = 0;
    have_temperature = false;
    delay_us(30000);
    if (icm_start()) devices |= HAVE_ICM;
    if (bmi_start()) devices |= HAVE_BMI;
    if (dps_begin()) devices |= HAVE_DPS;
    if (cfg->qmc5883l && compass_begin()) devices |= HAVE_MAG;
}

uint8_t sensors_present(void) { return devices; }

void sensors_read(Inputs *in, Compass *mag, uint32_t ms) {
    in->imu[0].fresh = in->imu[1].fresh = in->new_pressure = false;
    if (devices & HAVE_ICM) sample_imu(&in->imu[0], CHIP_ICM);
    if (devices & HAVE_BMI) sample_imu(&in->imu[1], CHIP_BMI);
    if ((devices & HAVE_DPS) && ms%4 == 0) read_pressure(in);
    if ((devices & HAVE_MAG) && ms%20 == 1) read_compass(mag);
}
