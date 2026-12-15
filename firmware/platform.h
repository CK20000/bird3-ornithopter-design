// SPDX-License-Identifier: Apache-2.0
#ifndef BIRD3_PLATFORM_H
#define BIRD3_PLATFORM_H
#include "bird3.h"
#ifdef __cplusplus
extern "C" {
#endif

// Raw QMC readings are diagnostics only. The M10 carrier/compass is unspecified.
typedef struct {
    int16_t x, y, z;
    bool valid;
} Compass;

// W25Q128 operations; no blocking wait for program or erase.
#define NO_ADDR UINT32_MAX
bool nor_io(uint8_t command, uint32_t address, const void *tx, void *rx, size_t count);
typedef struct {
    uint32_t ms;
    int32_t lat_e7, lon_e7, height_mm;
    uint16_t flags, battery_mv, servo_mv, esc_us, left_us, right_us;
    int16_t pitch_mrad, roll_mrad, pitch_rate_mrad, roll_rate_mrad, pitch_sp_mrad, roll_sp_mrad;
    int16_t climb_mm_s, acc_z_cms2, target_cm, mag_x, mag_y, mag_z;
    uint16_t beat_mhz, demand_mhz, speed_cms;
    uint8_t state, mode;
    uint32_t crc;
} LogRecord;

void store_open(Config *cfg);
void store_service(const Flight *f, const Compass *compass);
bool store_save(const Config *cfg, uint32_t now);
bool store_erase_logs(uint32_t now);
bool store_read(uint32_t index, LogRecord *record);
bool store_fault(void);
bool store_loaded(void);
bool store_recovery(void);
bool store_approved(void);
bool store_busy(void);
bool store_full(void);
uint32_t store_count(void);

// STM32 services. All I/O except USB and serial is owned by the foreground.
uint32_t micros(void);
uint32_t millis(void);
void delay_us(uint32_t us);
void platform_init(void);
void start_clock(const Config *cfg);
bool apply_outputs(const Outputs *out, uint32_t release);
bool deadline_fault(void);
uint32_t drdy_time(unsigned unit);
bool usb_power(void);
bool drdy_poll(uint16_t hz[2]);
void read_supply(Inputs *in, const Config *cfg);
void read_radios(Flight *f, uint32_t now);
void send_status(const Flight *f);
void indicate(const Flight *f);
void kick_watchdog(uint32_t release);

typedef enum { CHIP_ICM, CHIP_BMI, CHIP_NOR } Chip;
bool spi_io(Chip chip, const uint8_t *prefix, unsigned prefix_size,
            const void *tx, void *rx, size_t count);
bool i2c_read(uint8_t address, uint8_t reg, uint8_t *data, unsigned count);
bool i2c_write(uint8_t address, uint8_t reg, uint8_t data);
void sensors_init(const Config *cfg);
void sensors_read(Inputs *in, Compass *mag, uint32_t ms);
uint8_t sensors_present(void);

void console_init(void);
void console_task(const Flight *f, const Compass *mag);
#ifdef __cplusplus
}
#endif
#endif
