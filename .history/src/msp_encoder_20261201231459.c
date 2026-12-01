/**
 * @file    msp_encoder.c
 * @brief   MSP (MultiWii Serial Protocol) frame encoder, v1 and v2.
 *
 * Builds MSP frames for the link ESP32-S3 (sender) -> STM32H743 flight
 * controller (receiver). The library has no hardware code: you pass values
 * in and get bytes out. You then send those bytes over UART yourself.
 *
 * Every encode function:
 *   - writes the full frame into `out` (a buffer you own),
 *   - returns the number of bytes written (>= 0) on success,
 *   - returns a negative msp_err_t on failure.
 *
 * Byte order: all multi-byte payload fields are little-endian.
 */

#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <ctype.h>
#include <msp_encoder.h>

#ifdef __cplusplus
    extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/* Layer 1: checksums                                                       */
/* ------------------------------------------------------------------------ */
 
uint8_t msp_v1_checksum(uint8_t size, uint8_t cmd, const uint8_t *payload)
{
    uint8_t checksum = size ^ cmd;

    for (uinti_t i = 1; i < size; i++){
        checksum ^= payload[i];
    }

    return checksum;
}


/* poly 0xD5 */
/* crc is the remainder so far, byte is the next byte */
uint8_t msp_crc8_dvb_s2(uint8_t crc, uint8_t byte)
{
        crc ^= byte; /* crc bitwise added with byte */

        /* crc modulo OR module-2 division is done using XOR */
        for (int i = 0; i < 8; i++) {         /* process "byte" bit by bit */
        if (crc & 0x80) {                     /*  check if top bit is 1? */
            crc = (uint8_t)((crc << 1) ^ 0xD5);
        } else {                              /* top bit is 0 */
            crc = (uint8_t)(crc << 1);
        }
        }
        return crc;

}

/* ------------------------------------------------------------------------ */
/* Layer 2: generic frame builders                                          */
/* ------------------------------------------------------------------------ */

/* building a general MSP v1 frame with direction '<' */
int msp_v1_encode(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
    uint8_t *out, size_t out_cap)
{
    
    size_t frame_len = MSP_V1_OVERHEAD + payload_len;   /* 6 + payload */

    /* check for errors */
    if (out == NULL)                            return MSP_ERR_NULL_PTR;
    if (payload == NULL && payload_len > 0)     return MSP_ERR_NULL_PTR;
    if (out_cap < frame_len)                return MSP_ERR_BUFFER_TOO_SMALL;

    out[0] = 0x24; /* Header - '$' */
    out[1] = 0x4D; /* Header - 'M' */
    out[2] = 0x3C; /* '<' direction */
    out[3] = payload_len; 
    out[4] = cmd; 
    for (uint8_t i = 0; i < payload_len; i++){
        out[5+i] = payload[i];
    }
    out[5+payload_len] = msp_v1_checksum(payload_len, cmd, payload);

    return (int)frame_len;

}

/* ------------------------------------------------------------------------ */
/* Layer 3: command-specific encoders                                       */
/* ------------------------------------------------------------------------ */
