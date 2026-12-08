/**
 * @file    test_msp_1.c
 * @brief   Tests for msp_encoder.c, using the test vectors from msp_encoder.h.
 *
 * run the following terminal commands:
 gcc -Wall -Wextra -Iinclude -o build/test_msp_1 src/msp_encoder.c tests/test_msp_1.c
./build/test_msp_1
 */

#include <stdio.h>
#include <string.h>
#include "libmsp.h"

static int passed = 0;
static int failed = 0;

/* Check a single number. */
static void check_value(const char *name, int got, int expected)
{
    if (got == expected)
    {
        printf("PASS  %s\n", name);
        passed++;
    }
    else
    {
        printf("FAIL  %s: got %d (0x%02X), expected %d (0x%02X)\n",
               name, got, got & 0xFF, expected, expected & 0xFF);
        failed++;
    }
}

/* Print bytes as hex, e.g. "24 4D 3C". */
static void print_bytes(const uint8_t *bytes, int len)
{
    for (int i = 0; i < len; i++)
    {
        printf(" %02X", bytes[i]);
    }
    printf("\n");
}

/* Check an encoder's return value AND every byte it wrote. */
static void check_frame(const char *name, int ret, const uint8_t *out,
                        const uint8_t *expected, int expected_len)
{
    if (ret == expected_len && memcmp(out, expected, expected_len) == 0)
    {
        printf("PASS  %s\n", name);
        passed++;
    }
    else
    {
        printf("FAIL  %s: returned %d, expected %d\n", name, ret, expected_len);
        printf("        got:     ");
        print_bytes(out, ret > 0 ? ret : 0);
        printf("        expected:");
        print_bytes(expected, expected_len);
        failed++;
    }
}

int main(void)
{
    uint8_t buf[MSP_MAX_FRAME_LEN];
    int n;

    /* ---------------- Layer 1: v1 checksum ---------------- */
    printf("\n--- msp_v1_checksum ---\n");

    check_value("checksum, MSP_ATTITUDE, no payload",
                msp_v1_checksum(0, MSP_ATTITUDE, NULL), 0x6C);

    uint8_t rc_payload[] = {0xDC, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xDC, 0x05};
    check_value("checksum, SET_RAW_RC {1500,1500,1000,1500}",
                msp_v1_checksum(8, MSP_SET_RAW_RC, rc_payload), 0xF2);

    /* ---------------- Layer 1: CRC-8 ---------------- */
    printf("\n--- msp_crc8_dvb_s2 ---\n");

    /* Feed flag, cmd lo, cmd hi, len lo, len hi for MSP_ATTITUDE */
    uint8_t crc_bytes[] = {0x00, 0x6C, 0x00, 0x00, 0x00};
    uint8_t crc = 0;
    for (int i = 0; i < 5; i++)
    {
        crc = msp_crc8_dvb_s2(crc, crc_bytes[i]);
    }
    check_value("crc8, MSP_ATTITUDE header bytes", crc, 0xD8);

    /* A single step, from the walk-through table */
    check_value("crc8, one step: crc 0 + byte 0x6C", msp_crc8_dvb_s2(0, 0x6C), 0xEE);

    /* ---------------- Layer 2: v1 frames ---------------- */
    printf("\n--- msp_v1_encode ---\n");

    uint8_t v1_attitude[] = {0x24, 0x4D, 0x3C, 0x00, 0x6C, 0x6C};
    n = msp_v1_encode(MSP_ATTITUDE, NULL, 0, buf, sizeof buf);
    check_frame("v1, MSP_ATTITUDE", n, buf, v1_attitude, 6);

    uint8_t v1_rc[] = {0x24, 0x4D, 0x3C, 0x08, 0xC8,
                       0xDC, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xDC, 0x05, 0xF2};
    n = msp_v1_encode(MSP_SET_RAW_RC, rc_payload, 8, buf, sizeof buf);
    check_frame("v1, SET_RAW_RC with payload", n, buf, v1_rc, 14);

    /* Error cases */
    uint8_t exact[6];
    n = msp_v1_encode(MSP_ATTITUDE, NULL, 0, exact, sizeof exact);
    check_value("v1, buffer exactly 6 bytes is enough", n, 6);

    uint8_t small[5];
    n = msp_v1_encode(MSP_ATTITUDE, NULL, 0, small, sizeof small);
    check_value("v1, buffer of 5 bytes -> BUFFER_TOO_SMALL", n, MSP_ERR_BUFFER_TOO_SMALL);

    n = msp_v1_encode(MSP_ATTITUDE, NULL, 0, NULL, 100);
    check_value("v1, out = NULL -> NULL_PTR", n, MSP_ERR_NULL_PTR);

    n = msp_v1_encode(MSP_SET_RAW_RC, NULL, 8, buf, sizeof buf);
    check_value("v1, payload NULL but len 8 -> NULL_PTR", n, MSP_ERR_NULL_PTR);

    /* ---------------- Layer 2: v2 frames ---------------- */
    printf("\n--- msp_v2_encode ---\n");

    uint8_t v2_attitude[] = {0x24, 0x58, 0x3C, 0x00, 0x6C, 0x00, 0x00, 0x00, 0xD8};
    n = msp_v2_encode(MSP_ATTITUDE, 0, NULL, 0, buf, sizeof buf);
    check_frame("v2, MSP_ATTITUDE, flag 0", n, buf, v2_attitude, 9);

    uint8_t v2_attitude_flag1[] = {0x24, 0x58, 0x3C, 0x01, 0x6C, 0x00, 0x00, 0x00, 0x6E};
    n = msp_v2_encode(MSP_ATTITUDE, 1, NULL, 0, buf, sizeof buf);
    check_frame("v2, MSP_ATTITUDE, flag 1", n, buf, v2_attitude_flag1, 9);

    uint8_t rf_payload[] = {0xFF, 0x52, 0x03, 0x00, 0x00};
    uint8_t v2_rf[] = {0x24, 0x58, 0x3C, 0x00, 0x01, 0x1F, 0x05, 0x00,
                       0xFF, 0x52, 0x03, 0x00, 0x00, 0x23};
    n = msp_v2_encode(MSP2_SENSOR_RANGEFINDER, 0, rf_payload, 5, buf, sizeof buf);
    check_frame("v2, rangefinder (cmd 0x1F01, 5-byte payload)", n, buf, v2_rf, 14);

    /* Error cases */
    uint8_t small9[8];
    n = msp_v2_encode(MSP_ATTITUDE, 0, NULL, 0, small9, sizeof small9);
    check_value("v2, buffer of 8 bytes -> BUFFER_TOO_SMALL", n, MSP_ERR_BUFFER_TOO_SMALL);

    n = msp_v2_encode(MSP_ATTITUDE, 0, rf_payload, MSP_V2_MAX_PAYLOAD + 1, buf, sizeof buf);
    check_value("v2, payload over the limit -> PAYLOAD_TOO_BIG", n, MSP_ERR_PAYLOAD_TOO_BIG);

    n = msp_v2_encode(MSP_ATTITUDE, 0, NULL, 0, NULL, 100);
    check_value("v2, out = NULL -> NULL_PTR", n, MSP_ERR_NULL_PTR);

    /* ---------------- Layer 3: requests ---------------- */
    printf("\n--- msp_encode_request ---\n");

    n = msp_encode_request(MSP_ATTITUDE, buf, sizeof buf);
    check_frame("request, MSP_ATTITUDE", n, buf, v1_attitude, 6);

    uint8_t v1_status[] = {0x24, 0x4D, 0x3C, 0x00, 0x65, 0x65};
    n = msp_encode_request(MSP_STATUS, buf, sizeof buf);
    check_frame("request, MSP_STATUS", n, buf, v1_status, 6);

    /* ---------------- Summary ---------------- */
    printf("\n%d passed, %d failed\n", passed, failed);
    return failed == 0 ? 0 : 1;
}