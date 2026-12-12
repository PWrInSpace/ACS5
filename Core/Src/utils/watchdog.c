#include "utils/watchdog.h"

#include "main.h"

#define IWDG_KEY_ENABLE 0xCCCCu
#define IWDG_KEY_ACCESS 0x5555u
#define IWDG_KEY_RELOAD 0xAAAAu
/* LSI (about 32 kHz) / 32: one counter step per millisecond. */
#define IWDG_PR_DIV32   3u
#define IWDG_RLR_MAX    0xFFFu
/* Register updates finish within 6 LSI periods; this bounds the wait far above that. */
#define IWDG_SYNC_SPINS 1000000u

void watchdog_start(uint32_t timeout_ms)
{
    /* A core halted in the debugger must not be reset under the developer. */
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;

    IWDG1->KR  = IWDG_KEY_ENABLE;
    IWDG1->KR  = IWDG_KEY_ACCESS;
    IWDG1->PR  = IWDG_PR_DIV32;
    IWDG1->RLR = timeout_ms < IWDG_RLR_MAX ? timeout_ms : IWDG_RLR_MAX;
    for (uint32_t i = 0; i < IWDG_SYNC_SPINS && IWDG1->SR != 0u; i++) {}
    IWDG1->KR  = IWDG_KEY_RELOAD;
}

void watchdog_kick(void)
{
    IWDG1->KR = IWDG_KEY_RELOAD;
}
