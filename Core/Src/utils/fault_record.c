#include "utils/fault_record.h"

#include "main.h"
#include "utils/attributes.h"

#include <assert.h>

#define FAULT_RECORD_MAGIC 0xFA17FA17u

/* .noinit survives a system reset (not a power cycle); the magic tells a record from garbage. */
static volatile fault_record_t s_record ATTR_SECTION(".noinit");

static void store_and_reset(uint32_t kind) __attribute__((noreturn));
static void store_and_reset(uint32_t kind)
{
    s_record.kind  = kind;
    s_record.cfsr  = SCB->CFSR;
    s_record.hfsr  = SCB->HFSR;
    s_record.bfar  = SCB->BFAR;
    s_record.mmfar = SCB->MMFAR;
    s_record.magic = FAULT_RECORD_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

/* Reached only from the HardFault_Handler asm branch, which LTO cannot see. */
__attribute__((used, externally_visible)) void fault_record_hardfault(const uint32_t *frame)
{
    s_record.lr   = frame[5];
    s_record.pc   = frame[6];
    s_record.file = NULL;
    s_record.line = 0u;
    store_and_reset(FAULT_RECORD_HARDFAULT);
}

void fault_record_error_handler(uint32_t caller)
{
    s_record.pc   = 0u;
    s_record.lr   = caller;
    s_record.file = NULL;
    s_record.line = 0u;
    store_and_reset(FAULT_RECORD_ERROR_HANDLER);
}

void fault_record_assert(const char *file, int line)
{
    __disable_irq();
    s_record.file = file;
    s_record.line = (uint32_t)line;
    s_record.pc   = 0u;
    s_record.lr   = (uint32_t)__builtin_return_address(0);
    store_and_reset(FAULT_RECORD_ASSERT);
}

/* newlib's assert() lands here; without it a failed assert spins in _exit with no record. */
void __assert_func(const char *file, int line, const char *func, const char *expr)
{
    (void)func;
    (void)expr;
    fault_record_assert(file, line);
}

void fault_record_stack_overflow(const char *task)
{
    __disable_irq();
    s_record.file = task;
    s_record.line = 0u;
    s_record.pc   = 0u;
    s_record.lr   = (uint32_t)__builtin_return_address(0);
    store_and_reset(FAULT_RECORD_STACK);
}

bool fault_record_take(fault_record_t *out)
{
    const bool watchdog = (RCC->RSR & RCC_RSR_IWDG1RSTF) != 0u;
    RCC->RSR |= RCC_RSR_RMVF;

    if (s_record.magic != FAULT_RECORD_MAGIC) {
        if (!watchdog) return false;
        *out = (fault_record_t){.kind = FAULT_RECORD_WATCHDOG};
        return true;
    }
    *out = (fault_record_t){
        .magic = s_record.magic,
        .kind  = s_record.kind,
        .pc    = s_record.pc,
        .lr    = s_record.lr,
        .cfsr  = s_record.cfsr,
        .hfsr  = s_record.hfsr,
        .bfar  = s_record.bfar,
        .mmfar = s_record.mmfar,
        .file  = s_record.file,
        .line  = s_record.line,
    };
    s_record.magic = 0u;
    /* The record is read after a reset; a file pointer outside flash is not to be trusted. */
    if ((uint32_t)out->file < FLASH_BANK1_BASE || (uint32_t)out->file >= FLASH_END) out->file = NULL;
    return true;
}

const char *fault_record_kind_name(uint32_t kind)
{
    switch (kind) {
        case FAULT_RECORD_HARDFAULT:     return "HARDFAULT";
        case FAULT_RECORD_ERROR_HANDLER: return "ERROR_HANDLER";
        case FAULT_RECORD_ASSERT:        return "ASSERT";
        case FAULT_RECORD_WATCHDOG:      return "WATCHDOG";
        case FAULT_RECORD_STACK:         return "STACK_OVERFLOW";
        default:                         return "UNKNOWN";
    }
}
