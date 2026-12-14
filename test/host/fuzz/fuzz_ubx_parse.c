/* libFuzzer target: arbitrary GNSS UART bytes through the UBX parser, NAV-PVT decoder and ACK matcher. */
#include <stddef.h>
#include <stdint.h>

#include "sensor_drivers/gnss/ubx_parse.h"

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
    ubx_parser_t p;
    ubx_parser_init(&p);
    for (size_t i = 0; i < size; i++) {
        if (!ubx_parse_byte(&p, data[i])) continue;
        ubx_nav_pvt_t pvt;
        if (ubx_decode_nav_pvt(p.payload, p.len, &pvt)) (void)ubx_nav_pvt_has_position(&pvt);
        bool acked;
        (void)ubx_is_ack_for(&p, UBX_CLASS_CFG, UBX_ID_CFG_VALSET, &acked);
    }

    uint8_t frame[UBX_MAX_PAYLOAD + UBX_FRAME_OVERHEAD];
    const uint16_t len = size > UBX_MAX_PAYLOAD ? UBX_MAX_PAYLOAD : (uint16_t)size;
    (void)ubx_frame_build(frame, sizeof frame, UBX_CLASS_NAV, UBX_ID_NAV_PVT, data, len);
    return 0;
}
