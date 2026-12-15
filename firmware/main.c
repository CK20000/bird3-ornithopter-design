// SPDX-License-Identifier: Apache-2.0
// bird3 foreground scheduler and disarmed USB CDC maintenance console.
#include "platform.h"
#include "stm32f405xx.h"
#include "tusb.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef BIRD3_COMMISSIONED
#define BIRD3_COMMISSIONED 0
#endif

// Lab-only TinyUSB example VID/PID. Obtain a unique assignment before distribution.
static const tusb_desc_device_t device = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200, .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD, .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0xcafe, .idProduct = 0x4001, .bcdDevice = 0x0100,
    .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3, .bNumConfigurations = 1
};

static const uint8_t usb_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 500),
    TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, 64)
};

uint8_t const *tud_descriptor_device_cb(void) { return (const uint8_t *)&device; }
uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    return index ? NULL : usb_config;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t lang) {
    (void)lang;
    static uint16_t desc[32];
    unsigned n = 0;
    if (!index) {
        desc[++n] = 0x0409;
    } else if (index == 3) {
        const uint8_t *id = (const uint8_t *)UID_BASE;
        const char *hex = "0123456789ABCDEF";
        for (unsigned i = 0; i < 12; ++i) {
            desc[++n] = hex[id[i] >> 4];
            desc[++n] = hex[id[i] & 15];
        }
    } else if (index == 1 || index == 2) {
        const char *s = index == 1 ? "bird3" : "bird3 flight controller";
        while (*s) desc[++n] = (uint16_t)*s++;
    } else return NULL;
    desc[0] = (TUSB_DESC_STRING << 8) | (2*n + 2);
    return desc;
}

void OTG_FS_IRQHandler(void) { tud_int_handler(0); }
uint32_t tusb_time_millis_api(void) { return micros()/1000; }

static Flight flight;
static Config staging;
static bool usb_ready, attached, usb_seen, vbus;
static uint8_t vbus_run;
static uint16_t drdy_hz[2];
static bool drdy_ok = true;
static uint32_t peak_us, late_ticks;
static char reply[1024], line[96];
static size_t used, position;
static bool discard, streaming, waiting;
static uint32_t index_next, index_end;

// Board: VBUS reaches PA9 through R9/R10 (3.0 .. 3.6 V), so the pin is read as a
// plain input. A change counts after 20 ms of agreement: a spike on the divider
// must not latch the USB arming lock in flight.
static bool cable_present(void) {
    if (usb_power() == vbus) {
        vbus_run = 0;
    } else if (++vbus_run >= 20) {
        vbus = !vbus;
        vbus_run = 0;
    }
    return vbus;
}

void console_init(void) {
    staging = flight.cfg;
    usb_ready = tusb_init();
    if (usb_ready) {
        // The core's own VBUS comparator expects VBUS itself on PA9: switch it off
        // (session forced valid). D+ is pulled up only while the pin reads a cable.
        USB_OTG_FS->GCCFG = (USB_OTG_FS->GCCFG & ~(USB_OTG_GCCFG_VBUSASEN | USB_OTG_GCCFG_VBUSBSEN))
                            | USB_OTG_GCCFG_NOVBUSSENS;
    }
    unsigned high = 0;
    for (unsigned i = 0; i < 8; ++i) {
        high += usb_power();
        delay_us(500);
    }
    vbus = high > 4;
    attached = vbus;
    usb_seen = vbus;
    if (usb_ready && !attached) tud_disconnect();
}

static void show_settings(void) {
    size_t pos = 0;
#define PRINT_SETTING(key, initial, lo, hi) \
    pos += (size_t)snprintf(reply + pos, sizeof(reply) - pos, #key " %ld [%d,%d]\r\n", \
                            (long)staging.key, lo, hi);
    B3_SETTINGS(PRINT_SETTING)
#undef PRINT_SETTING
    (void)pos;
}

static bool change_setting(char *key) {
    char *value = strchr(key, ' ');
    if (!value) return false;
    *value++ = 0;
    char *end = NULL;
    long v = strtol(value, &end, 10);
    if (end == value || *end || v < -10000 || v > 10000) return false;
    return config_set(&staging, key, (int32_t)v);
}

static void csv_row(uint32_t index) {
    LogRecord r;
    if (!store_read(index, &r)) {
        snprintf(reply, sizeof(reply), "# invalid CRC or read error at %lu\r\n", (unsigned long)index);
        return;
    }
    snprintf(reply, sizeof(reply),
        "%lu,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%ld,%d,%d,%d,%u,%u,%ld,%ld,%u,%d,%d,%d\r\n",
        (unsigned long)r.ms, r.state, r.mode, r.flags, r.battery_mv, r.servo_mv, r.esc_us, r.left_us,
        r.right_us, r.pitch_mrad, r.roll_mrad, r.pitch_rate_mrad, r.roll_rate_mrad,
        r.pitch_sp_mrad, r.roll_sp_mrad, (long)r.height_mm, r.climb_mm_s, r.acc_z_cms2,
        r.target_cm, r.beat_mhz, r.demand_mhz, (long)r.lat_e7, (long)r.lon_e7, r.speed_cms,
        r.mag_x, r.mag_y, r.mag_z);
}

static void command(char *s, const Flight *f, const Compass *mag) {
    if (!strcmp(s, "imu")) {
        // Static alignment and bias checks do not require arming the controller.
        const ImuState *a = &f->imu[0], *b = &f->imu[1];
        snprintf(reply, sizeof(reply),
            "ICM age=%u accel_mg=%d,%d,%d rate_mrad_s=%d,%d,%d bias_mrad_s=%d,%d,%d\r\n"
            "BMI age=%u accel_mg=%d,%d,%d rate_mrad_s=%d,%d,%d bias_mrad_s=%d,%d,%d\r\n",
            a->age, (int)(a->acc.x*1000/B3_G), (int)(a->acc.y*1000/B3_G), (int)(a->acc.z*1000/B3_G),
            (int)(a->gyro.x*1000), (int)(a->gyro.y*1000), (int)(a->gyro.z*1000),
            (int)(a->bias.x*1000), (int)(a->bias.y*1000), (int)(a->bias.z*1000),
            b->age, (int)(b->acc.x*1000/B3_G), (int)(b->acc.y*1000/B3_G), (int)(b->acc.z*1000/B3_G),
            (int)(b->gyro.x*1000), (int)(b->gyro.y*1000), (int)(b->gyro.z*1000),
            (int)(b->bias.x*1000), (int)(b->bias.y*1000), (int)(b->bias.z*1000));
    } else if (!strcmp(s, "status")) {
        snprintf(reply, sizeof(reply),
            "bird3 commissioned=%d usb_lock=1 sensors=%02x state=%u flags=%04x trip=%04x "
            "cal=%u imu_age=%u,%u rc=%u,%u,%u,%u,%u,%u lq=%u\r\n"
            "bat_mv=%d bec_mv=%d pitch_mrad=%d roll_mrad=%d height_mm=%ld fix=%u sats=%u "
            "lat_e7=%ld lon_e7=%ld mag=%d,%d,%d valid=%u\r\n"
            "loaded=%u recovery=%u approved=%u records=%lu full=%u busy=%u fault=%u max_tick_us=%lu late=%lu\r\n"
            "board=" B3_BOARD_NAME " drdy_hz=%u,%u drdy_ok=%u\r\n",
            BIRD3_COMMISSIONED, sensors_present(), f->state, f->flags, f->trip, f->calibrated,
            f->imu[0].age, f->imu[1].age, f->rc.ch[0], f->rc.ch[1], f->rc.ch[2], f->rc.ch[3],
            f->rc.ch[4], f->rc.ch[5], f->rc.quality, (int)(1000*f->battery_v), (int)(1000*f->rail_v),
            (int)(1000*f->pitch), (int)(1000*f->roll), (long)(1000*f->baro.height), f->nav.fix,
            f->nav.sats, (long)f->nav.lat_e7, (long)f->nav.lon_e7, mag->x, mag->y, mag->z, mag->valid,
            store_loaded(), store_recovery(), store_approved(), (unsigned long)store_count(), store_full(), store_busy(), store_fault(),
            (unsigned long)peak_us, (unsigned long)late_ticks, drdy_hz[0], drdy_hz[1], drdy_ok);
    } else if (!strcmp(s, "config")) {
        show_settings();
    } else if (store_busy() || waiting) {
        strcpy(reply, "BUSY\r\n");
    } else if (!strncmp(s, "set ", 4)) {
        strcpy(reply, change_setting(s + 4) ? "OK staged\r\n" : "ERR key, range or bounds\r\n");
    } else if (!strcmp(s, "defaults")) {
        config_defaults(&staging);
        strcpy(reply, "OK defaults staged\r\n");
    } else if (!strcmp(s, "save")) {
        waiting = store_save(&staging, f->now);
        strcpy(reply, waiting ? "Writing inactive slot; reload on restart\r\n" : "ERR save\r\n");
    } else if (!strcmp(s, "erase LOGS")) {
        waiting = store_erase_logs(f->now);
        strcpy(reply, waiting ? "Erasing logs\r\n" : "ERR no logs or flash fault\r\n");
    } else if (!strcmp(s, "dump") && !store_fault()) {
        streaming = true;
        index_next = 0;
        index_end = store_count();
        strcpy(reply, "ms,state,mode,flags,vbat_mv,bec_mv,esc_us,left_us,right_us,pitch_mrad,roll_mrad,"
               "pitch_rate_mrad_s,roll_rate_mrad_s,pitch_sp_mrad,roll_sp_mrad,h_mm,climb_mm_s,az_cm_s2,"
               "h_sp_cm,beat_mHz,demand_mHz,lat_e7,lon_e7,speed_cm_s,mx,my,mz\r\n");
    } else {
        strcpy(reply, "status | imu | config | set KEY INTEGER | defaults | save | dump | stop | erase LOGS\r\n");
    }
}

void console_task(const Flight *f, const Compass *mag) {
    if (!usb_ready) return;
    bool power = vbus;
    if (power != attached) {
        attached = power;
        if (power) tud_connect();
        else tud_disconnect();
    }
    if (power) tud_task_ext(0, false);
    if (!power || !tud_cdc_connected() || f->state == ARMED) {
        used = position = 0;
        streaming = discard = false;
        reply[0] = 0;
        return;
    }
    if (!reply[position]) {
        reply[0] = 0;
        position = 0;
        if (waiting && !store_busy()) {
            waiting = false;
            strcpy(reply, store_fault() ? "ERR verify\r\n" : "OK verified\r\n");
        }
        for (int k = 0; k < 64 && !reply[0] && tud_cdc_available(); ++k) {
            int ch = tud_cdc_read_char();
            if (ch == '\n' || ch == '\r') {
                line[used] = 0;
                if (discard) strcpy(reply, "ERR line\r\n");
                else if (streaming && !strcmp(line, "stop")) {
                    streaming = false;
                    strcpy(reply, "# stopped\r\n");
                } else if (used && !streaming) command(line, f, mag);
                used = 0;
                discard = false;
            } else if (used < sizeof(line) - 1 && ch >= 32 && ch < 127) {
                line[used++] = (char)ch;
            } else discard = true;
        }
        if (streaming && !reply[0]) {
            if (index_next < index_end) csv_row(index_next++);
            else {
                streaming = false;
                strcpy(reply, "# end\r\n");
            }
        }
    }
    if (reply[position]) {
        size_t n = strlen(reply + position);
        size_t available = tud_cdc_write_available();
        if (n > available) n = available;
        if (n) {
            position += tud_cdc_write(reply + position, n);
            tud_cdc_write_flush();
        }
    }
}

int main(void) {
    platform_init();
    Config cfg;
    store_open(&cfg);
    sensors_init(&cfg);
    flight_init(&flight, &cfg);
    console_init();
    start_clock(&cfg);
    Inputs input = {0};
    Compass mag = {0};
    uint32_t last = 0;
    for (;;) {
        uint32_t now = millis();
        if (now == last) {
            // TIM6 can arrive between the time check and WFI. Recheck under
            // PRIMASK; a pending interrupt wakes the core even while masked.
            __disable_irq();
            if (millis() == last) {
                __DSB();
                __WFI();
            }
            __enable_irq();
            continue;
        }
        uint32_t begin = micros();
        input.timing_error = deadline_fault() || now - last != 1;
        if (input.timing_error) ++late_ticks;
        last = now;
        usb_seen |= cable_present();
        drdy_ok = drdy_poll(drdy_hz);
        // Linking a flight build does not bypass USB or commissioning interlocks.
        input.permit = BIRD3_COMMISSIONED && drdy_ok && store_loaded() && store_approved() && !usb_seen && !deadline_fault();
        read_radios(&flight, now);
        uint32_t edge[2] = {drdy_time(0), drdy_time(1)};
        sensors_read(&input, &mag, now);
        for (unsigned unit = 0; unit < 2; ++unit) {
            Imu *s = &input.imu[unit];
            s->timed = true;
            s->sample_us = edge[unit];
            if (drdy_time(unit) != edge[unit] || micros() - edge[unit] > 2000u)
                s->fresh = false; // read straddled a new conversion or has no recent DRDY
        }
        read_supply(&input, &flight.cfg);
        flight_tick(&flight, &input, now);
        if (!apply_outputs(&flight.out, now)) {
            ++late_ticks;
            flight.flags |= OVERRUN;
            flight.trip |= OVERRUN;
            flight.state = FAILSAFE;
            flight.out.esc_us = B3_MIN_PWM;
            flight.out.hz = 0;
        }
        store_service(&flight, &mag);
        send_status(&flight);
        indicate(&flight);
        if (usb_seen) console_task(&flight, &mag);
        uint32_t elapsed = micros() - begin;
        if (elapsed > peak_us) peak_us = elapsed;
        kick_watchdog(now);
    }
}
