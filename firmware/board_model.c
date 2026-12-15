// SPDX-License-Identifier: Apache-2.0
// Runs board.c on a PC. The STM32 peripherals are plain memory here, and what the
// pin code leaves in the GPIO registers is compared with the list below. That list
// was written out pin by pin from the KiCad netlist (bird3_fc.net) and does not use
// board.h: the two descriptions of the board have to meet in the registers.
#include <math.h>
#include <stdio.h>
#include <string.h>

#define B3_BOARD_MODEL
#include "stm32f405xx.h"

static GPIO_TypeDef model_gpio[4];
static RCC_TypeDef model_rcc;
static PWR_TypeDef model_pwr;
static FLASH_TypeDef model_flash;
static TIM_TypeDef model_tim2, model_tim3, model_tim6, model_tim8;
static IWDG_TypeDef model_iwdg;
static ADC_TypeDef model_adc1;
static ADC_Common_TypeDef model_adc_common;
static SPI_TypeDef model_spi[3];
static I2C_TypeDef model_i2c1;
static USART_TypeDef model_usart1, model_usart2;
static EXTI_TypeDef model_exti;
static SYSCFG_TypeDef model_syscfg;

#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef GPIOD
#undef RCC
#undef PWR
#undef FLASH
#undef TIM2
#undef TIM3
#undef TIM6
#undef TIM8
#undef IWDG
#undef ADC1
#undef ADC123_COMMON
#undef SPI1
#undef SPI2
#undef SPI3
#undef I2C1
#undef USART1
#undef USART2
#undef EXTI
#undef SYSCFG
#define GPIOA (&model_gpio[0])
#define GPIOB (&model_gpio[1])
#define GPIOC (&model_gpio[2])
#define GPIOD (&model_gpio[3])
#define RCC (&model_rcc)
#define PWR (&model_pwr)
#define FLASH (&model_flash)
#define TIM2 (&model_tim2)
#define TIM3 (&model_tim3)
#define TIM6 (&model_tim6)
#define TIM8 (&model_tim8)
#define IWDG (&model_iwdg)
#define ADC1 (&model_adc1)
#define ADC123_COMMON (&model_adc_common)
#define SPI1 (&model_spi[0])
#define SPI2 (&model_spi[1])
#define SPI3 (&model_spi[2])
#define I2C1 (&model_i2c1)
#define USART1 (&model_usart1)
#define USART2 (&model_usart2)
#define EXTI (&model_exti)
#define SYSCFG (&model_syscfg)

#include "board.c"

ModelCore model_core;
int model_priority[96];
unsigned char model_enabled[96];
uint32_t model_primask;
uint32_t _stack, _sidata, _sdata, _edata, _sbss, _ebss;
void OTG_FS_IRQHandler(void) {}

#define CHECK(condition) do { \
    if (!(condition)) { \
        printf("board model, line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

// GPIOx_MODER codes
enum { M_IN = 0, M_OUT = 1, M_ALT = 2, M_ANALOG = 3 };

typedef struct {
    char port;
    unsigned pin, mode, pull, drain, af;   // pull: 0 none, 1 up, 2 down; drain: 1 = open drain
    int level;                             // output level, -1 = not an output
    const char *net;
} Want;

// Every pin of ports A to D as the netlist of bird3_fc 0.1 needs it once the reset
// code has run and before the PWM timers start.
static const Want wanted[] = {
    {'A',  0, M_ANALOG, 0, 0,  0, -1, "/UART4_TX"},  // pad or strap, not used
    {'A',  1, M_ANALOG, 0, 0,  0, -1, "/UART4_RX"},  // pad or strap, not used
    {'A',  2, M_ALT,    0, 0,  7, -1, "/GPS_TX"},
    {'A',  3, M_ALT,    1, 0,  7, -1, "/GPS_RX"},  // J7.4, floats without a GPS
    {'A',  4, M_OUT,    0, 0,  0,  1, "/IMU1_CS"},  // chip select of U2, idle high
    {'A',  5, M_ALT,    0, 0,  5, -1, "/IMU1_SCK"},
    {'A',  6, M_ALT,    0, 0,  5, -1, "/IMU1_MISO"},
    {'A',  7, M_ALT,    0, 0,  5, -1, "/IMU1_MOSI"},
    {'A',  8, M_ANALOG, 0, 0,  0, -1, "/LED_STRIP"},  // pad or strap, not used
    {'A',  9, M_IN,     0, 0,  0, -1, "/VBUS_SENSE"},  // R9/R10 define the level
    {'A', 10, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'A', 11, M_ALT,    0, 0, 10, -1, "/USB_DM"},
    {'A', 12, M_ALT,    0, 0, 10, -1, "/USB_DP"},
    {'A', 13, M_ALT,    1, 0,  0, -1, "/SWDIO"},  // left as reset leaves it
    {'A', 14, M_ALT,    2, 0,  0, -1, "/SWCLK"},  // left as reset leaves it
    {'A', 15, M_OUT,    0, 0,  0,  1, "/FLASH_CS"},  // chip select of U5, idle high (was JTDI)
    {'B',  0, M_OUT,    0, 0,  0,  0, "Net-(U1-PB0)"},  // ESC through R11: low until the timer runs
    {'B',  1, M_ANALOG, 0, 0,  0, -1, "/MOTOR2"},  // pad or strap, not used
    {'B',  2, M_ANALOG, 0, 0,  0, -1, "/BOOT1"},  // pad or strap, not used
    {'B',  3, M_OUT,    0, 0,  0,  0, "/BUZZER"},  // gate of Q1: low = off (was JTDO)
    {'B',  4, M_OUT,    0, 0,  0,  1, "/LED2"},  // D6 green, cathode: high = off (was NJTRST)
    {'B',  5, M_OUT,    0, 0,  0,  1, "/LED1"},  // D5 red, cathode: high = off
    {'B',  6, M_ALT,    0, 0,  7, -1, "/CRSF_TX"},
    {'B',  7, M_ALT,    1, 0,  7, -1, "/CRSF_RX"},  // J6.3, floats without a receiver
    {'B',  8, M_ALT,    0, 1,  4, -1, "/I2C1_SCL"},  // open drain, R14 2k2 to +3V3
    {'B',  9, M_ALT,    0, 1,  4, -1, "/I2C1_SDA"},  // open drain, R15 2k2 to +3V3
    {'B', 10, M_ANALOG, 0, 0,  0, -1, "/UART3_TX"},  // pad or strap, not used
    {'B', 11, M_ANALOG, 0, 0,  0, -1, "/UART3_RX"},  // pad or strap, not used
    {'B', 12, M_OUT,    0, 0,  0,  1, "/IMU2_CS"},  // chip select of U3, idle high
    {'B', 13, M_ALT,    0, 0,  5, -1, "/IMU2_SCK"},
    {'B', 14, M_ALT,    0, 0,  5, -1, "/IMU2_MISO"},
    {'B', 15, M_ALT,    0, 0,  5, -1, "/IMU2_MOSI"},
    {'C',  0, M_ANALOG, 0, 0,  0, -1, "/VBAT_SENSE"},  // R1/R2
    {'C',  1, M_ANALOG, 0, 0,  0, -1, "/CURR_SENSE"},  // pad or strap, not used
    {'C',  2, M_ANALOG, 0, 0,  0, -1, "/ADC_SPARE"},  // pad or strap, not used
    {'C',  3, M_ANALOG, 0, 0,  0, -1, "/SERVO_SENSE"},  // R3/R4
    {'C',  4, M_IN,     2, 0,  0, -1, "/IMU1_INT"},  // U2 INT1, no resistor on the net
    {'C',  5, M_IN,     2, 0,  0, -1, "/IMU2_INT"},  // U3 INT1, no resistor on the net
    {'C',  6, M_OUT,    0, 0,  0,  0, "/SERVO_L_PWM"},  // J1.1 through R5: low until the timer runs
    {'C',  7, M_OUT,    0, 0,  0,  0, "/SERVO_R_PWM"},  // J2.1 through R6: low until the timer runs
    {'C',  8, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'C',  9, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'C', 10, M_ALT,    0, 0,  6, -1, "/FLASH_SCK"},
    {'C', 11, M_ALT,    0, 0,  6, -1, "/FLASH_MISO"},
    {'C', 12, M_ALT,    0, 0,  6, -1, "/FLASH_MOSI"},
    {'C', 13, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'C', 14, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'C', 15, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
    {'D',  2, M_ANALOG, 0, 0,  0, -1, "open"},  // not connected
};

static int pin_is(const Want *w) {
    const GPIO_TypeDef *p = &model_gpio[w->port - 'A'];
    unsigned mode = (p->MODER >> 2*w->pin) & 3, pull = (p->PUPDR >> 2*w->pin) & 3;
    unsigned drain = (p->OTYPER >> w->pin) & 1, af = (p->AFR[w->pin/8] >> 4*(w->pin%8)) & 15;
    int level = (int)((p->ODR >> w->pin) & 1);
    int same = mode == w->mode && pull == w->pull && drain == w->drain && af == w->af &&
               (w->level < 0 || level == w->level);
    if (!same) {
        printf("P%c%u (%s): mode %u pull %u drain %u AF%u level %d, wanted mode %u pull %u drain %u AF%u level %d\n",
               w->port, w->pin, w->net, mode, pull, drain, af, level, w->mode, w->pull, w->drain, w->af, w->level);
    }
    return same;
}

static int out(char port, unsigned pin) {
    return (int)((model_gpio[port - 'A'].ODR >> pin) & 1);
}

static void power_on_reset(void) {
    memset(model_gpio, 0, sizeof model_gpio);
    // RM0090: PA13/PA14/PA15 and PB3/PB4 start as JTAG/SWD pins.
    GPIOA->MODER = 0xA8000000u;
    GPIOA->OSPEEDR = 0x0C000000u;
    GPIOA->PUPDR = 0x64000000u;
    GPIOB->MODER = 0x00000280u;
    GPIOB->OSPEEDR = 0x000000C0u;
    GPIOB->PUPDR = 0x00000100u;
}

int main(void) {
    // 1. Pin states after the reset code.
    power_on_reset();
    pins();
    int good = 1;
    for (unsigned i = 0; i < sizeof wanted/sizeof *wanted; ++i) good &= pin_is(&wanted[i]);
    CHECK(good);
    CHECK(sizeof wanted/sizeof *wanted == 49);              // 16 + 16 + 16 + PD2
    CHECK(GPIOD->MODER == 3u << 4 && GPIOD->PUPDR == 0);    // nothing else on port D was touched

    // 2. PWM: the ESC and servo pins go to TIM3 (AF2) and TIM8 (AF3), 1 us per count.
    Config cfg;
    config_defaults(&cfg);
    pwm_init(&cfg);
    const Want esc = {'B', 0, M_ALT, 0, 0, 2, -1, "ESC"}, left = {'C', 6, M_ALT, 0, 0, 3, -1, "servo L"},
               right = {'C', 7, M_ALT, 0, 0, 3, -1, "servo R"};
    CHECK(pin_is(&esc) && pin_is(&left) && pin_is(&right));
    CHECK(TIM3->PSC == 83 && TIM3->ARR == 3999 && TIM3->CCR3 == 1000 && (TIM3->CCER & TIM_CCER_CC3E));
    CHECK(TIM8->PSC == 167 && TIM8->ARR == 19999 && TIM8->CCR1 == 1500 && TIM8->CCR2 == 1500);
    CHECK(TIM8->BDTR & TIM_BDTR_MOE);
    motor_off();
    const Want stopped = {'B', 0, M_OUT, 0, 0, 2, 0, "ESC forced low"};
    CHECK(pin_is(&stopped) && TIM3->CCER == 0);

    // 3. LEDs light on a low pin (D5 red on PB5, D6 green on PB4); the buzzer gate is active high (PB3).
    Flight f;
    memset(&f, 0, sizeof f);
    f.state = DISARMED;
    f.flags = LOCKED;
    indicate(&f);
    CHECK(out('B', 5) == 0 && out('B', 4) == 1 && out('B', 3) == 0);   // red on, green in its dark half
    f.now = 500;
    indicate(&f);
    CHECK(out('B', 5) == 0 && out('B', 4) == 0);                       // green blinks on
    f.state = ARMED;
    f.flags = 0;
    indicate(&f);
    CHECK(out('B', 5) == 1 && out('B', 4) == 0 && out('B', 3) == 0);   // armed: green steady, red dark
    f.state = FAILSAFE;
    f.now = 1050;
    indicate(&f);
    CHECK(out('B', 5) == 0 && out('B', 3) == 1);                       // alarm: red and a buzzer pulse
    f.now = 1150;
    indicate(&f);
    CHECK(out('B', 3) == 0);

    // 4. VBUS is a level on PA9 (divider R9/R10).
    CHECK(!usb_power());
    GPIOA->IDR = 1u << 9;
    CHECK(usb_power());

    // 5. Data-ready lines: PC4 -> EXTI4, PC5 -> EXTI9_5, rising edges, lowest priority.
    drdy_start();
    CHECK((SYSCFG->EXTICR[1] & 0xffu) == 0x22u);
    CHECK(EXTI->RTSR == 0x30u && EXTI->FTSR == 0 && EXTI->IMR == 0x30u);
    CHECK(model_enabled[EXTI4_IRQn] && model_enabled[EXTI9_5_IRQn]);
    CHECK(model_priority[EXTI4_IRQn] == 6 && model_priority[EXTI9_5_IRQn] == 6);
    uint16_t hz[2] = {0, 0};
    for (int ms = 0; ms < 1000; ++ms) {
        imu1_drdy_irq();
        imu2_drdy_irq();
        if (ms%5 < 3) imu2_drdy_irq();
        CHECK(drdy_poll(hz));
    }
    CHECK(hz[0] == 1000 && hz[1] == 1600);
    for (int i = 0; i < 40; ++i) imu1_drdy_irq();                       // a chattering line
    CHECK(!drdy_poll(hz) && EXTI->IMR == 0x20u);                        // is masked, the other one stays

    // 6. Supply monitors: 1.000 V at either ADC pin is 11.0 V of battery or 2.0 V of servo rail.
    Inputs in;
    memset(&in, 0, sizeof in);
    ADC1->SR = ADC_SR_EOC;
    ADC1->DR = 1241;
    read_supply(&in, &cfg);
    CHECK(fabsf(in.battery_v - 11.0008f) < 0.002f && fabsf(in.rail_v - 2.00015f) < 0.001f);
    CHECK(ADC1->SQR3 == 13);

    // 7. Buses: U2 on SPI1 with PA4, U3 on SPI2 with PB12, U5 on SPI3 with PA15.
    const Chip chips[] = {CHIP_ICM, CHIP_BMI, CHIP_NOR};
    const char select_port[] = {'A', 'B', 'A'};
    const unsigned select_pin[] = {4, 12, 15};
    for (int i = 0; i < 3; ++i) {
        uint8_t address = 0x80, reply = 0;
        for (int j = 0; j < 3; ++j) {
            model_spi[j].SR = SPI_SR_TXE | SPI_SR_RXNE;
            model_spi[j].DR = 0;
        }
        CHECK(spi_io(chips[i], &address, 1, NULL, &reply, 1));
        for (int j = 0; j < 3; ++j) CHECK((model_spi[j].DR != 0) == (i == j));
        CHECK(out(select_port[i], select_pin[i]) == 1);
    }
    f = (Flight){0};
    f.rc.valid = true;
    f.rc.last_rc_ms = 14;
    ms_count = 16;
    USART1->SR = USART_SR_NE | USART_SR_RXNE;
    receiver_irq();
    read_radios(&f,16);
    CHECK(f.rc.valid && f.rc.last_rc_ms == 14 && receiver.errors == 1);
    receiver_irq();
    receiver_irq();
    read_radios(&f,17);
    CHECK(!f.rc.valid);
    Outputs sample = {.esc_us = 1555, .left_us = 1360, .right_us = 1650};
    TIM6->SR = 0;
    TIM6->CNT = 810;
    CHECK(apply_outputs(&sample,16));
    CHECK(TIM3->CCR3 == 1555 && TIM8->CCR1 == 1360 && TIM8->CCR2 == 1650);
    TIM6->CNT = 960;
    CHECK(!apply_outputs(&sample,16) && stalled && TIM3->CCR3 == B3_MIN_PWM);
    stalled = false;
    TIM6->CNT = 0;
    TIM6->SR = TIM_SR_UIF;
    CHECK(!apply_outputs(&sample,16));
    stalled = false;
    tick_irq();
    CHECK(!apply_outputs(&sample,16));
    puts("PASS v4 isolated UART error, burst rejection and late commit interlock");
    puts("PASS board layer on a PC: 49 pin states against the netlist, SWD kept, PWM pins, LED and buzzer levels, "
         "VBUS pin, data-ready routing, supply scaling, bus selects");
    return 0;
}
