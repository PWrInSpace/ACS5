/* Wrap behavior of the 32->64-bit DWT counter extension. */
#include "test_assert.h"
#include <stdio.h>

#include "utils/timestamp_math.h"

int main(void)
{
    counter64_t c = {0};

    CHECK(counter64_extend(&c, 1000u) == 1000u);
    CHECK(counter64_extend(&c, 5000u) == 5000u);

    /* Counter wraps between calls: 0xFFFFF000 -> 0x100 is 0x1100 cycles. */
    c = (counter64_t){0};
    counter64_extend(&c, 0xFFFFF000u);
    uint64_t after = counter64_extend(&c, 0x100u);
    CHECK(after == 0xFFFFF000ull + 0x1100ull);

    /* Repeated wraps keep adding the half-range step. */
    uint64_t prev = after;
    uint32_t raw  = 0x100u;
    for (int i = 0; i < 10; i++) {
        raw += 0x80000000u;
        after = counter64_extend(&c, raw);
        CHECK(after == prev + 0x80000000ull);
        prev = after;
    }

    return test_report("timestamp_math");
}
