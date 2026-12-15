// SPDX-License-Identifier: Apache-2.0
// The application owns the F405 (no HAL or RTOS). Every pin, divider and polarity
// comes from board.h, which `python build.py pcb` compares with the KiCad files.
#include "platform.h"
#include "stm32f405xx.h"
#include <string.h>

extern uint32_t _stack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);
void Reset_Handler(void);
void OTG_FS_IRQHandler(void);
static void fault(void);
static void tick_irq(void);
static void receiver_irq(void);
static void gps_irq(void);
static void imu1_drdy_irq(void);
static void imu2_drdy_irq(void);

typedef void (*Vector)(void);
__attribute__((used, section(".isr_vector")))
static const Vector vectors[98] = {
    [0] = (Vector)&_stack, [1] = Reset_Handler,
    [2 ... 16+9] = fault,
    [16+EXTI4_IRQn] = imu1_drdy_irq,
    [16+11 ... 16+22] = fault,
    [16+EXTI9_5_IRQn] = imu2_drdy_irq,
    [16+24 ... 16+36] = fault,
    [16+USART1_IRQn] = receiver_irq,
    [16+USART2_IRQn] = gps_irq,
    [16+39 ... 16+53] = fault,
    [16+TIM6_DAC_IRQn] = tick_irq,
    [16+55 ... 16+66] = fault,
    [16+OTG_FS_IRQn] = OTG_FS_IRQHandler,
    [16+68 ... 16+81] = fault
};

uint32_t SystemCoreClock = 168000000u;
static volatile uint32_t ms_count, last_kick_ms;
static volatile bool stalled;
static uint16_t left_park, right_park;

// ---- the board's pin table ------------------------------------------------------------
typedef enum {
    ST_ANALOG, ST_IN_FLOAT, ST_IN_PULLDOWN, ST_OUT_LOW, ST_OUT_HIGH,
    ST_ALT, ST_ALT_PULLUP, ST_ALT_DRAIN
} PinState;
// Port index as SYSCFG_EXTICR counts them (plain numbers: they are compared with table entries).
#define PORT_A 0
#define PORT_B 1
#define PORT_C 2
#define PORT_D 3
#define PORT_H 7
enum {
#define X(name, port, pin, first, af, function, net, other) SIG_##name,
    B3_PINS(X)
#undef X
    SIGNALS
};
enum {
#define X(name, port, pin, first, af, function, net, other) \
    PORT_OF_##name = PORT_##port, PIN_OF_##name = pin, AF_OF_##name = af,
    B3_PINS(X)
#undef X
};
typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin, first, af;
} Wire;
static const Wire wires[SIGNALS] = {
#define X(name, port, pin, first, af, function, net, other) [SIG_##name] = {GPIO##port, pin, ST_##first, af},
    B3_PINS(X)
#undef X
};

// The peripherals used below are tied to pins by the STM32F405, not by this file.
_Static_assert(PORT_OF_IMU1_INT == PORT_C && PIN_OF_IMU1_INT == 4, "IMU1 data ready needs the EXTI4 vector");
_Static_assert(PORT_OF_IMU2_INT == PORT_C && PIN_OF_IMU2_INT == 5, "IMU2 data ready needs line 5 of EXTI9_5");
_Static_assert(PORT_OF_VBAT_ADC == PORT_C && PIN_OF_VBAT_ADC <= 5, "ADC1_IN10..15 are PC0..PC5");
_Static_assert(PORT_OF_SERVO_ADC == PORT_C && PIN_OF_SERVO_ADC <= 5, "ADC1_IN10..15 are PC0..PC5");
_Static_assert(AF_OF_ESC == 2 && AF_OF_SERVO_L == 3 && AF_OF_SERVO_R == 3, "TIM3 is AF2, TIM8 is AF3");
_Static_assert(B3_HSE_HZ % 1000000u == 0 && B3_HSE_HZ >= 4000000u && B3_HSE_HZ <= 26000000u, "PLL input");

// Every level the firmware puts on a pin goes through here.
static inline void drive(GPIO_TypeDef *port, uint32_t set_reset) {
    port->BSRR = set_reset;
#ifdef B3_BOARD_MODEL
    // On a PC (board_model.c) the registers are plain memory: do what the port does.
    port->ODR = (port->ODR | (set_reset & 0xffffu)) & ~(set_reset >> 16);
#endif
}

static void set(unsigned s, bool high) {
    const Wire *w = &wires[s];
    drive(w->port, 1u << (high ? w->pin : w->pin + 16));
}

static bool level(unsigned s) {
    const Wire *w = &wires[s];
    return (w->port->IDR >> w->pin) & 1u;
}

static void motor_off(void) {
    // Do not depend on the next PWM update event when the foreground has failed.
    const Wire *w = &wires[SIG_ESC];
    TIM3->CCER = 0;
    TIM3->CCR3 = B3_MIN_PWM;
    drive(w->port, 1u << (w->pin + 16));
    w->port->MODER = (w->port->MODER & ~(3u << 2*w->pin)) | (1u << 2*w->pin);
}

static void fault(void) {
    __disable_irq();
    if (RCC->APB1ENR & RCC_APB1ENR_TIM3EN) motor_off();
    if (RCC->APB2ENR & RCC_APB2ENR_TIM8EN) TIM8->BDTR = 0;
    // If the watchdog has started it will restart into locked, minimum throttle.
    for (;;) __NOP();
}

void Reset_Handler(void) {
    SCB->CPACR |= 0xfu << 20;
    __DSB();
    __ISB();
    SCB->VTOR = (uint32_t)vectors;
    const uint32_t *src = &_sidata;
    for (uint32_t *p = &_sdata; p < &_edata; ++p) *p = *src++;
    for (uint32_t *p = &_sbss; p < &_ebss; ++p) *p = 0;
    main();
    fault();
}

static void wait_clock(volatile uint32_t *reg, uint32_t mask, uint32_t expected) {
    for (uint32_t n = 0; n < 4000000; ++n) if ((*reg & mask) == expected) return;
    fault(); // outputs are never enabled on a bad clock
}

static void clocks(void) {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;
    RCC->CR |= RCC_CR_HSEON;
    wait_clock(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_5WS;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    // M = HSE in MHz (8), N=336, P=2, Q=7: SYSCLK=168, APB1=42, APB2=84, USB=48 MHz.
    RCC->PLLCFGR = (B3_HSE_HZ/1000000u) | (336u << 6) | RCC_PLLCFGR_PLLSRC_HSE | (7u << 24);
    RCC->CR |= RCC_CR_PLLON;
    wait_clock(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    wait_clock(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);
    RCC->CR |= RCC_CR_CSSON; // clock failure enters fault via NMI
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                    RCC_AHB1ENR_GPIODEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM6EN |
                    RCC_APB1ENR_SPI2EN | RCC_APB1ENR_SPI3EN | RCC_APB1ENR_I2C1EN |
                    RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN | RCC_APB2ENR_USART1EN | RCC_APB2ENR_SPI1EN |
                    RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    TIM2->PSC = 84 - 1;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
}

uint32_t micros(void) { return TIM2->CNT; }
uint32_t millis(void) { return ms_count; }
void delay_us(uint32_t us) {
    uint32_t start = micros();
    while (micros() - start < us) __NOP();
}

static void configure(GPIO_TypeDef *port, unsigned n, PinState state, unsigned af) {
    //                                 MODER, PUPDR, open drain
    static const uint8_t modes[][3] = {
        [ST_ANALOG] = {3, 0, 0},      [ST_IN_FLOAT] = {0, 0, 0},  [ST_IN_PULLDOWN] = {0, 2, 0},
        [ST_OUT_LOW] = {1, 0, 0},     [ST_OUT_HIGH] = {1, 0, 0},  [ST_ALT] = {2, 0, 0},
        [ST_ALT_PULLUP] = {2, 1, 0},  [ST_ALT_DRAIN] = {2, 0, 1}
    };
    const unsigned mode = modes[state][0], pull = modes[state][1], drain = modes[state][2];
    const unsigned shift = 2*n, bank = n/8, idx = (n%8)*4;
    // The level is latched before the pin becomes an output.
    if (state == ST_OUT_LOW) drive(port, 1u << (n + 16));
    if (state == ST_OUT_HIGH) drive(port, 1u << n);
    port->AFR[bank] = (port->AFR[bank] & ~(15u << idx)) | ((mode == 2 ? af : 0u) << idx);
    port->PUPDR = (port->PUPDR & ~(3u << shift)) | (pull << shift);
    port->OTYPER = (port->OTYPER & ~(1u << n)) | (drain << n);
    port->OSPEEDR = (port->OSPEEDR & ~(3u << shift)) | (2u << shift);
    port->MODER = (port->MODER & ~(3u << shift)) | (mode << shift);
}

// Hands a pin that started as a plain output to its timer.
static void alternate(unsigned s) {
    configure(wires[s].port, wires[s].pin, ST_ALT, wires[s].af);
}

static void pins(void) {
    // Plain outputs, inputs and analog pins first: the chip selects are high, the
    // ESC and servo lines low, the LEDs and the buzzer off (LEDs light on a low
    // pin) before any bus pin is handed to its peripheral. Making PB3, PB4 and
    // PA15 outputs also releases them from JTAG; SWD on PA13/PA14 is not touched.
    for (unsigned pass = 0; pass < 2; ++pass) {
        for (unsigned s = 0; s < SIGNALS; ++s) {
            const Wire *w = &wires[s];
            if ((w->first >= ST_ALT) == (pass == 1)) configure(w->port, w->pin, w->first, w->af);
        }
    }
#define X(port, pin, net) configure(GPIO##port, pin, ST_ANALOG, 0);
    B3_UNUSED_PINS(X)
#undef X
}

// PA9 sees VBUS through R9/R10 (3.0 .. 3.6 V with a cable in, pulled to ground
// without): a plain digital input. The OTG core's own VBUS comparator is not used.
bool usb_power(void) { return level(SIG_VBUS); }

static void pwm_init(const Config *cfg) {
    // Dedicated, independent 1 us counters. PWM1 with preload; positive pulses.
    left_park = (uint16_t)cfg->left_us;
    right_park = (uint16_t)cfg->right_us;
    TIM3->PSC = 84 - 1;
    TIM3->ARR = 4000 - 1;                     // 250 Hz ESC PWM (not DShot)
    TIM3->CCR3 = B3_MIN_PWM;
    TIM3->CCMR2 = (6u << 4) | TIM_CCMR2_OC3PE;
    TIM3->CCER = TIM_CCER_CC3E;
    TIM3->EGR = TIM_EGR_UG;
    TIM8->PSC = 168 - 1;
    TIM8->ARR = 20000 - 1;                    // HS-55, 50 Hz
    TIM8->CCR1 = left_park;
    TIM8->CCR2 = right_park;
    TIM8->CCMR1 = (6u << 4) | (6u << 12) | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM8->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM8->BDTR = TIM_BDTR_MOE;
    TIM8->EGR = TIM_EGR_UG;
    alternate(SIG_ESC);
    alternate(SIG_SERVO_L);
    alternate(SIG_SERVO_R);
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    TIM8->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

// TIM6 counts microseconds within the current release. Keep an explicit
// 50 us commit reserve, to be measured against hardware worst case.
static bool same_release(uint32_t release) {
    return !stalled && ms_count == release && !(TIM6->SR & TIM_SR_UIF) && TIM6->CNT < 950u;
}

bool apply_outputs(const Outputs *out, uint32_t release) {
    __disable_irq();
    bool valid = same_release(release);
    if (valid) {
        TIM8->CR1 |= TIM_CR1_UDIS;
        TIM8->CCR1 = out->left_us;
        TIM8->CCR2 = out->right_us;
        TIM8->CR1 &= ~TIM_CR1_UDIS;
        TIM3->CCR3 = out->esc_us;
    } else {
        stalled = true;
        motor_off();
        TIM8->CCR1 = left_park;
        TIM8->CCR2 = right_park;
    }
    __enable_irq();
    return valid;
}

static void tick_irq(void) {
    TIM6->SR = 0;
    ++ms_count;
    if (ms_count - last_kick_ms > 4 || stalled) {
        stalled = true;
        motor_off();
        TIM8->CCR1 = left_park;
        TIM8->CCR2 = right_park;
    }
}

bool deadline_fault(void) { return stalled; }

// ---- IMU data-ready lines (U2.4 -> PC4, U3.4 -> PC5) ------------------------------------
// The flight loop reads both sensors over SPI and does not depend on these nets.
// Capture rising edges for comparison; the foreground rejects a sample spanning another edge.
static volatile uint32_t drdy_edges[2], latest_edge_us[2];
uint32_t drdy_time(unsigned unit) { return latest_edge_us[unit]; }
static volatile uint8_t drdy_burst[2];
static volatile bool drdy_storm;

static void drdy_irq(unsigned i, uint32_t line) {
    EXTI->PR = line;
    latest_edge_us[i] = micros();
    ++drdy_edges[i];
    // 1 kHz and 1.6 kHz are expected. A line that chatters is masked for good
    // before it can starve the foreground.
    if (++drdy_burst[i] > 32) {
        EXTI->IMR &= ~line;
        drdy_storm = true;
    }
}

static void imu1_drdy_irq(void) { drdy_irq(0, 1u << PIN_OF_IMU1_INT); }
static void imu2_drdy_irq(void) { drdy_irq(1, 1u << PIN_OF_IMU2_INT); }

static void drdy_start(void) {
    const uint32_t lines = (1u << PIN_OF_IMU1_INT) | (1u << PIN_OF_IMU2_INT);
    // EXTI4 and EXTI5 share SYSCFG_EXTICR2; both inputs are on port C.
    uint32_t route = SYSCFG->EXTICR[1];
    route &= ~((15u << 4*(PIN_OF_IMU1_INT - 4)) | (15u << 4*(PIN_OF_IMU2_INT - 4)));
    route |= ((uint32_t)PORT_OF_IMU1_INT << 4*(PIN_OF_IMU1_INT - 4)) |
             ((uint32_t)PORT_OF_IMU2_INT << 4*(PIN_OF_IMU2_INT - 4));
    SYSCFG->EXTICR[1] = route;
    EXTI->FTSR &= ~lines;
    EXTI->RTSR |= lines;                     // both sensors are set to active-high pulses
    EXTI->PR = lines;
    EXTI->IMR |= lines;
    NVIC_SetPriority(EXTI4_IRQn, 6);         // below the tick, the receiver, GPS and USB
    NVIC_SetPriority(EXTI9_5_IRQn, 6);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
}

// Call once per millisecond. hz: edges counted in the last whole second.
bool drdy_poll(uint16_t hz[2]) {
    static uint32_t counted[2];
    static uint16_t rate[2], ticks;
    drdy_burst[0] = drdy_burst[1] = 0;
    if (++ticks >= 1000) {
        ticks = 0;
        for (unsigned i = 0; i < 2; ++i) {
            uint32_t total = drdy_edges[i];
            uint32_t edges = total - counted[i];
            counted[i] = total;
            rate[i] = edges > UINT16_MAX ? UINT16_MAX : (uint16_t)edges;
        }
    }
    hz[0] = rate[0];
    hz[1] = rate[1];
    return !drdy_storm;
}

void start_clock(const Config *cfg) {
    pwm_init(cfg);
    TIM6->PSC = 84 - 1;
    TIM6->ARR = 1000 - 1;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 0);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
    IWDG->KR = 0xcccc;
    IWDG->KR = 0x5555;
    IWDG->PR = 0;                              // LSI / 4; nominal 125 ms
    IWDG->RLR = 999;
    IWDG->KR = 0xaaaa;
    drdy_start();
}

void kick_watchdog(uint32_t release) {
    __disable_irq();
    if (same_release(release)) {
        last_kick_ms = release;
        IWDG->KR = 0xaaaa;
    } else {
        stalled = true;
        motor_off();
    }
    __enable_irq();
}

static bool adc(unsigned channel, uint16_t *value) {
    ADC1->SQR3 = channel;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t start = micros();
    while (!(ADC1->SR & ADC_SR_EOC)) if (micros() - start > 30) return false;
    *value = (uint16_t)ADC1->DR;
    return true;
}

// ADC1_IN10..IN15 are PC0..PC5; VREF+ is VDDA (3.3 V through R18) on this package.
#define ADC_CHANNEL(name) (10u + PIN_OF_##name)
#define DIVIDER(top, bottom) ((float)((top) + (bottom))/(float)(bottom))

void read_supply(Inputs *in, const Config *cfg) {
    uint16_t a = 0, b = 0;
    if (!adc(ADC_CHANNEL(VBAT_ADC), &a) || !adc(ADC_CHANNEL(SERVO_ADC), &b)) a = b = 0;
    // Nominal divider ratios of the board; the permille settings hold the measured correction.
    in->battery_v = a*(3.3f/4095/1000)*DIVIDER(B3_VBAT_TOP_OHM, B3_VBAT_BOTTOM_OHM)*cfg->vbat_permille;
    in->rail_v = b*(3.3f/4095/1000)*DIVIDER(B3_SERVO_TOP_OHM, B3_SERVO_BOTTOM_OHM)*cfg->bec_permille;
}

typedef struct {
    uint8_t bytes[256];
    volatile uint8_t head, tail;
    volatile bool lost;
    volatile uint32_t errors, burst_ms;
    volatile uint8_t burst;
} RxRing;

static RxRing receiver, gps;
static GpsParser gps_parser;
static const uint32_t gps_rates[] = {38400, 9600, 115200, 57600};
static uint32_t last_baud_ms;
static unsigned baud_index;
static uint8_t txbuf[32];
static volatile uint8_t txpos, txlen;

static void uart_init(USART_TypeDef *uart, uint32_t bus, uint32_t rate) {
    uart->CR1 = 0;
    uart->BRR = (bus + rate/2)/rate;
    (void)uart->SR;
    (void)uart->DR;
    uart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
}

static void receive(USART_TypeDef *uart, RxRing *buffer, uint32_t sr) {
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        uint8_t b = (uint8_t)uart->DR;
        uint8_t next = (uint8_t)(buffer->head + 1u);
        if (next == buffer->tail || (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))) {
            ++buffer->errors;
            // Discard isolated bad bytes; CRC and parser timeout reject their frame.
            // Never refresh the last valid timestamp. A dropped queue or burst is fatal.
            if (ms_count - buffer->burst_ms >= 20) {
                buffer->burst_ms = ms_count;
                buffer->burst = 0;
            }
            if (next == buffer->tail || (sr & USART_SR_ORE) || ++buffer->burst >= 3)
                buffer->lost = true;
            return;
        }
        buffer->bytes[buffer->head] = b;
        __DMB();
        buffer->head = next;
    }
}

static void receiver_irq(void) {
    uint32_t sr = USART1->SR;
    receive(USART1, &receiver, sr);
    if ((sr & USART_SR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        if (txpos < txlen) USART1->DR = txbuf[txpos++];
        if (txpos == txlen) {
            USART1->CR1 &= ~USART_CR1_TXEIE;
            txlen = 0;
        }
    }
}

static void gps_irq(void) { receive(USART2, &gps, USART2->SR); }

static uint8_t pop(RxRing *r) {
    uint8_t b = r->bytes[r->tail];
    __DMB();
    ++r->tail;
    return b;
}

void read_radios(Flight *f, uint32_t now) {
    if (receiver.lost) {
        receiver.lost = false;
        receiver.tail = receiver.head;
        f->rc.used = 0;
        f->rc.valid = false;
    }
    uint8_t stop = receiver.head;
    while (receiver.tail != stop) crsf_byte(&f->rc, pop(&receiver), now);
    if (gps.lost) {
        gps.lost = false;
        gps.tail = gps.head;
        gps_parser.used = 0;
    }
    stop = gps.head;
    while (gps.tail != stop) gps_byte(&gps_parser, &f->nav, pop(&gps), now);
    if (now - f->nav.sentence_ms > 3500) f->nav.receiving = false;
    if (!f->nav.receiving && now - last_baud_ms > 2800) {
        last_baud_ms = now;
        baud_index = (baud_index + 1) % (sizeof(gps_rates)/sizeof(*gps_rates));
        NVIC_DisableIRQ(USART2_IRQn);
        gps_parser.used = 0;
        gps.tail = gps.head;
        uart_init(USART2, 42000000, gps_rates[baud_index]);
        NVIC_EnableIRQ(USART2_IRQn);
    }
}

void send_status(const Flight *f) {
    static uint32_t last;
    static unsigned slot;
    if (f->now - last < 50 || txlen) return;
    last = f->now;
    size_t n = crsf_telemetry(f, slot++, txbuf);
    if (n) {
        txpos = 0;
        __DMB();
        txlen = (uint8_t)n;
        USART1->CR1 |= USART_CR1_TXEIE;
    }
}

void indicate(const Flight *f) {
    bool alarm = f->state == FAILSAFE || (f->state == ARMED &&
                 (f->flags & (LOW_BAT | DEGRADED | NO_HEIGHT)));
    bool green = f->state == ARMED || ((f->now / (f->arm_ready ? 100 : 500)) & 1u);
    bool red = alarm || (f->flags & (LOCKED | BAD_IMU | IMU_MISMATCH | BAD_RAIL | BAD_BAT | BAD_RC)) ||
               store_fault() || store_full();
    bool buzzer = alarm && (f->now % 500 < 100);
    // D6 (green, silkscreen "T") and D5 (red, "S") light on a low pin; the buzzer
    // pads switch on a high gate.
    set(SIG_LED_GREEN, green ? B3_LED_ON_LEVEL : !B3_LED_ON_LEVEL);
    set(SIG_LED_RED, red ? B3_LED_ON_LEVEL : !B3_LED_ON_LEVEL);
    set(SIG_BUZZER, buzzer ? B3_BUZZER_ON_LEVEL : !B3_BUZZER_ON_LEVEL);
}

// SPI1 at 10.5 MHz, SPI2 at 5.25 MHz and SPI3 at 21 MHz. All mode 0.
static void spi_begin(SPI_TypeDef *spi, uint32_t baud) {
    spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | baud;
    spi->CR1 |= SPI_CR1_SPE;
}

bool spi_io(Chip chip, const uint8_t *prefix, unsigned prefix_size,
            const void *tx, void *rx, size_t count) {
    SPI_TypeDef *bus = chip == CHIP_ICM ? SPI1 : chip == CHIP_BMI ? SPI2 : SPI3;
    const unsigned select = chip == CHIP_ICM ? SIG_IMU1_CS : chip == CHIP_BMI ? SIG_IMU2_CS : SIG_FLASH_CS;
    const uint8_t *src = tx;
    uint8_t *dest = rx;
    uint32_t start = micros();
    uint32_t deadline = 35 + (uint32_t)(count + prefix_size)*3;
    bool ok = false;
    set(select, false);
    for (size_t i = 0; i < prefix_size + count; ++i) {
        uint8_t b = i < prefix_size ? prefix[i] : src ? src[i - prefix_size] : 0xff;
        while (!(bus->SR & SPI_SR_TXE)) if (micros() - start > deadline) goto done;
        *(volatile uint8_t *)&bus->DR = b;
        while (!(bus->SR & SPI_SR_RXNE)) if (micros() - start > deadline) goto done;
        uint8_t r = *(volatile uint8_t *)&bus->DR;
        if (dest && i >= prefix_size) dest[i - prefix_size] = r;
    }
    while (bus->SR & SPI_SR_BSY) if (micros() - start > deadline) goto done;
    ok = !(bus->SR & (SPI_SR_MODF | SPI_SR_OVR));
done:
    set(select, true);
    if (!ok) {
        (void)bus->DR;
        (void)bus->SR;
    }
    return ok;
}

bool nor_io(uint8_t op, uint32_t addr, const void *src, void *dest, size_t n) {
    uint8_t prefix[4] = {op, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr};
    return spi_io(CHIP_NOR, prefix, addr == NO_ADDR ? 1 : 4, src, dest, n);
}

static void i2c_init(void) {
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
    I2C1->CR2 = 42;
    I2C1->CCR = I2C_CCR_FS | 35; // 42 MHz, fast mode, duty 2, 400 kHz
    I2C1->TRISE = 13;
    I2C1->OAR1 = 1u << 14;
    I2C1->CR1 = I2C_CR1_PE;
}

static bool wait_i2c(uint32_t mask, uint32_t start) {
    for (;;) {
        uint32_t status = I2C1->SR1;
        if (status & (I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR | I2C_SR1_OVR)) return false;
        if (status & mask) return true;
        if (micros() - start > 350) return false;
    }
}

static bool stop_bad_bus(void) {
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->SR1 = 0;
    delay_us(5);
    i2c_init();
    return false;
}

static bool start_i2c(uint8_t addr, uint8_t reg, uint32_t start) {
    while ((I2C1->SR2 & I2C_SR2_BUSY) || (I2C1->CR1 & I2C_CR1_STOP))
        if (micros() - start > 65) return false;
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_START;
    if (!wait_i2c(I2C_SR1_SB, start)) return false;
    I2C1->DR = addr << 1;
    if (!wait_i2c(I2C_SR1_ADDR, start)) return false;
    (void)I2C1->SR2;
    I2C1->DR = reg;
    return wait_i2c(I2C_SR1_BTF, start);
}

bool i2c_write(uint8_t addr, uint8_t reg, uint8_t value) {
    uint32_t start = micros();
    if (!start_i2c(addr, reg, start)) return stop_bad_bus();
    I2C1->DR = value;
    if (!wait_i2c(I2C_SR1_BTF, start)) return stop_bad_bus();
    I2C1->CR1 |= I2C_CR1_STOP;
    return true;
}

bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *p, unsigned n) {
    if (!n || n > 8) return false;
    uint32_t start = micros();
    if (!start_i2c(addr, reg, start)) return stop_bad_bus();
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_START | (n > 1 ? I2C_CR1_ACK : 0) |
                (n == 2 ? I2C_CR1_POS : 0);
    if (!wait_i2c(I2C_SR1_SB, start)) return stop_bad_bus();
    I2C1->DR = (addr << 1) | 1;
    if (!wait_i2c(I2C_SR1_ADDR, start)) return stop_bad_bus();
    // RM0090: final NACK/STOP sequencing is different for one, two and N bytes.
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    (void)I2C1->SR2;
    if (n == 1) I2C1->CR1 |= I2C_CR1_STOP;
    if (n == 2) I2C1->CR1 &= ~I2C_CR1_ACK;
    __set_PRIMASK(irq);
    if (n == 1) {
        if (!wait_i2c(I2C_SR1_RXNE, start)) return stop_bad_bus();
        *p = (uint8_t)I2C1->DR;
        return true;
    }
    while (n > 3) {
        if (!wait_i2c(I2C_SR1_RXNE, start)) return stop_bad_bus();
        *p++ = (uint8_t)I2C1->DR;
        --n;
    }
    if (n == 3) {
        if (!wait_i2c(I2C_SR1_BTF, start)) return stop_bad_bus();
        I2C1->CR1 &= ~I2C_CR1_ACK;
        *p++ = (uint8_t)I2C1->DR;
    }
    if (!wait_i2c(I2C_SR1_BTF, start)) return stop_bad_bus();
    __disable_irq();
    I2C1->CR1 |= I2C_CR1_STOP;
    *p++ = (uint8_t)I2C1->DR;
    *p = (uint8_t)I2C1->DR;
    __set_PRIMASK(irq);
    return true;
}

void platform_init(void) {
    clocks();
    pins();
    spi_begin(SPI1, SPI_CR1_BR_1);
    spi_begin(SPI2, SPI_CR1_BR_1);
    spi_begin(SPI3, 0);
    i2c_init();
    ADC123_COMMON->CCR = ADC_CCR_ADCPRE_0;  // APB2 / 4 = 21 MHz
    ADC1->SMPR1 = (5u << 3*PIN_OF_VBAT_ADC) | (5u << 3*PIN_OF_SERVO_ADC);  // 112 cycles each
    ADC1->CR2 = ADC_CR2_ADON;
    delay_us(5000);
    uart_init(USART1, 84000000, 420000);
    uart_init(USART2, 42000000, gps_rates[0]);
    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_SetPriority(USART2_IRQn, 2);
    NVIC_SetPriority(OTG_FS_IRQn, 4);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
}
