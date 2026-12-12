#include "log/log_record.h"

#include <string.h>

/* Built in RAM on first use: flash data reads are uncached with the D-cache off. */
static uint32_t s_crc_table[256];

static void crc_table_init(void)
{
    for (uint32_t i = 0; i < 256u; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
        s_crc_table[i] = c;
    }
}

uint32_t log_crc32(const void *data, size_t len)
{
    if (s_crc_table[1] == 0u)
        crc_table_init();
    const uint8_t *p = data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--)
        crc = (crc >> 8) ^ s_crc_table[(crc ^ *p++) & 0xFFu];
    return ~crc;
}

void log_record_seal(log_record_t *r, uint32_t seq, uint32_t boot_id)
{
    r->magic   = LOG_RECORD_MAGIC;
    r->version = LOG_RECORD_VERSION;
    r->size    = (uint16_t)sizeof *r;
    r->seq     = seq;
    r->boot_id = boot_id;
    r->crc32   = log_crc32(r, offsetof(log_record_t, crc32));
}

bool log_record_valid(const log_record_t *r)
{
    return r->magic == LOG_RECORD_MAGIC && r->version == LOG_RECORD_VERSION &&
           r->size == sizeof *r && r->crc32 == log_crc32(r, offsetof(log_record_t, crc32));
}

unsigned log_file_number(const char *name)
{
    if (strlen(name) != 11u || strncmp(name, "LOG_", 4) != 0 || strcmp(name + 7, ".BIN") != 0)
        return 0u;
    unsigned n = 0u;
    for (int i = 4; i < 7; i++)
    {
        if (name[i] < '0' || name[i] > '9')
            return 0u;
        n = n * 10u + (unsigned)(name[i] - '0');
    }
    return n;
}
