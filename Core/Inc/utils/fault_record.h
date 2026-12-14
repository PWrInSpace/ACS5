/* Last fatal error, kept across the reset it triggers and reported at the next boot. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    FAULT_RECORD_HARDFAULT     = 1,
    FAULT_RECORD_ERROR_HANDLER = 2,
    FAULT_RECORD_ASSERT        = 3,
    FAULT_RECORD_WATCHDOG      = 4, /* from the reset flags; no other field is set */
    FAULT_RECORD_STACK         = 5, /* task stack overflow; file holds the task name */
} fault_record_kind_t;

typedef struct
{
    uint32_t magic;
    uint32_t kind; /* fault_record_kind_t */
    uint32_t pc;   /* HardFault: stacked PC */
    uint32_t lr;   /* HardFault: stacked LR; otherwise the caller */
    uint32_t cfsr, hfsr, bfar, mmfar;
    const char *file; /* assert: source file; stack: task name (a flash string, valid after reset) */
    uint32_t line;    /* assert: source line */
} fault_record_t;

/* Record a HardFault from its exception stack frame, then reset. */
void fault_record_hardfault(const uint32_t *frame) __attribute__((noreturn));

/* Record a call to Error_Handler from caller, then reset. */
void fault_record_error_handler(uint32_t caller) __attribute__((noreturn));

/* Record a failed configASSERT or assert(), then reset. */
void fault_record_assert(const char *file, int line) __attribute__((noreturn));

/* Record a task stack overflow, task a flash string or NULL, then reset. */
void fault_record_stack_overflow(const char *task) __attribute__((noreturn));

/* Copy out and clear the record left by the previous run, or a watchdog record if the watchdog
 * reset it, and clear the reset flags; false after a clean power-on or reset. Call once. */
bool fault_record_take(fault_record_t *out);

const char *fault_record_kind_name(uint32_t kind);
