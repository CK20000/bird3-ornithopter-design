// SPDX-License-Identifier: Apache-2.0
// Stand-in for the CMSIS core header when board.c runs on a PC (board_model.c):
// the build copies it beside the STM32 device header under the name core_cm4.h.
#ifndef __CORE_CM4_H_GENERIC
#define __CORE_CM4_H_GENERIC
#include <stdint.h>

#define __I   volatile const
#define __O   volatile
#define __IO  volatile
#define __IM  volatile const
#define __OM  volatile
#define __IOM volatile

typedef struct {
    volatile uint32_t CPACR, VTOR;
} ModelCore;
extern ModelCore model_core;
#define SCB (&model_core)

extern int model_priority[96];
extern unsigned char model_enabled[96];
extern uint32_t model_primask;

static inline void NVIC_SetPriority(IRQn_Type irq, uint32_t priority) {
    if (irq >= 0) model_priority[irq] = (int)priority;
}
static inline void NVIC_EnableIRQ(IRQn_Type irq) { model_enabled[irq] = 1; }
static inline void NVIC_DisableIRQ(IRQn_Type irq) { model_enabled[irq] = 0; }
static inline void __disable_irq(void) { model_primask = 1; }
static inline void __enable_irq(void) { model_primask = 0; }
static inline uint32_t __get_PRIMASK(void) { return model_primask; }
static inline void __set_PRIMASK(uint32_t value) { model_primask = value; }
static inline void __NOP(void) {}
static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline void __DMB(void) {}
static inline void __WFI(void) {}
#endif
