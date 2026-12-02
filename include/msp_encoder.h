/**
 * @file    msp_encoder.h
 * @brief   MSP (MultiWii Serial Protocol) frame encoder, v1 and v2.
 *
 * Builds MSP frames for the link ESP32-S3 (sender) -> STM32H743 flight
 * controller (receiver). The library has no hardware code: you pass values
 * in and get bytes out. You then send those bytes over UART yourself.
 *
 * Every encode function:
 *   - writes the full frame into `buffer` (a buffer you own),
 *   - returns the number of bytes written (>= 0) on success,
 *   - returns a negative msp_err_t on failure.
 *
 * Byte order: all multi-byte payload fields are little-endian.
 */

#ifndef MSP_ENCODER_H
#define MSP_ENCODER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------ */
/* Frame constants                                                          */
/* ------------------------------------------------------------------------ */

#define MSP_PREAMBLE '$'
#define MSP_V1_MARKER 'M'
#define MSP_V2_MARKER 'X'
#define MSP_DIR_TO_FC '<'
#define MSP_DIR_FROM_FC '>'
#define MSP_DIR_ERROR '!'

/* v1: '$' 'M' '<' size cmd | payload | checksum */
#define MSP_V1_HEADER_LEN 5u
#define MSP_V1_OVERHEAD (MSP_V1_HEADER_LEN + 1u)
#define MSP_V1_MAX_PAYLOAD 255u

/* v2: '$' 'X' '<' flag cmd_lo cmd_hi len_lo len_hi | payload | crc8 */
#define MSP_V2_HEADER_LEN 8u
#define MSP_V2_OVERHEAD (MSP_V2_HEADER_LEN + 1u)
#ifndef MSP_V2_MAX_PAYLOAD
#define MSP_V2_MAX_PAYLOAD 512u /* override with -DMSP_V2_MAX_PAYLOAD=... */
#endif
#ifndef MSP_V2_CRC_POLY
#define MSP_V2_CRC_POLY 0xD5 
#endif
#define MSP_MAX_RC_CHANNELS    18u   /* Betaflight/INAV MAX_SUPPORTED_RC_CHANNEL_COUNT */


/* Buffer size big enough for any frame this library can produce. */
#define MSP_MAX_FRAME_LEN (MSP_V2_OVERHEAD + MSP_V2_MAX_PAYLOAD)
#define MSP_MAX_MOTORS         8u

/* ------------------------------------------------------------------------ */
/* Command IDs                                                              */
/* Standard Betaflight/INAV numbering, so SITL and configurators can be     */
/* used for testing.                                                        */
/* ------------------------------------------------------------------------ */

typedef enum {
  /* Identification */
  MSP_API_VERSION = 1,
  MSP_FC_VARIANT = 2,
  MSP_FC_VERSION = 3,
  MSP_BOARD_INFO = 4,

  /* Telemetry requests (no payload) */
  MSP_STATUS = 101,
  MSP_RAW_IMU = 102,
  MSP_MOTOR = 104,
  MSP_RC = 105,
  MSP_ATTITUDE = 108,
  MSP_ALTITUDE = 109,
  MSP_ANALOG = 110,
  MSP_PID = 112,

  /* Setters / actions */
  MSP_SET_RAW_RC = 200,
  MSP_SET_PID = 202,
  MSP_ACC_CALIBRATION = 205,
  MSP_SET_MOTOR = 214,
  MSP_EEPROM_WRITE = 250
} msp_cmd_v1_t;

typedef enum {
  /* INAV sensor messages - verify payload layout against INAV source. */
  MSP2_SENSOR_RANGEFINDER = 0x1F01,
  MSP2_SENSOR_OPTIC_FLOW = 0x1F02
} msp_cmd_v2_t;

/* ------------------------------------------------------------------------ */
/* Error codes                                                              */
/* ------------------------------------------------------------------------ */

typedef enum {
  MSP_OK = 0,
  MSP_ERR_NULL_PTR = -1,         /* buffer (or a required input) was NULL */
  MSP_ERR_BUFFER_TOO_SMALL = -2, /* buffer_cap < frame length            */
  MSP_ERR_PAYLOAD_TOO_BIG = -3,  /* payload exceeds version limit     */
  MSP_ERR_BAD_ARG = -4           /* e.g. channel count out of range   */

  /* decoding (FC -> ESP32 replies) */
    MSP_ERR_BAD_FRAME       = -5,  /* not a '$M>' frame, or cut short   */
    MSP_ERR_CHECKSUM        = -6,  /* checksum mismatch: corrupted      */
    MSP_ERR_FC_REJECTED     = -7,  /* FC replied '!': command refused   */
    MSP_ERR_WRONG_CMD       = -8,  /* frame is for a different command  */
    MSP_ERR_SHORT_PAYLOAD   = -9   /* payload too short for this msg    */

} msp_err_t;

/* ------------------------------------------------------------------------ */
/* Layer 1: checksums                                                       */
/* ------------------------------------------------------------------------ */

/**
 * v1 checksum: XOR of size, cmd and every payload byte.
 */
uint8_t msp_v1_checksum(uint8_t size, uint8_t cmd, const uint8_t *payload);

/**
 * One step of CRC-8/DVB-S2 (poly 0xD5, init 0x00).
 * Start with crc = 0 and feed flag, cmd(2), len(2), then payload bytes.
 */
uint8_t msp_crc8_dvb_s2(uint8_t crc, uint8_t byte);

/* ------------------------------------------------------------------------ */
/* Layer 2: generic frame builders                                          */
/* ------------------------------------------------------------------------ */

/**
 * Build an MSP v1 frame (direction '<').
 *
 * Test vector: cmd = MSP_ATTITUDE, no payload
 *   -> 24 4D 3C 00 6C 6C   (returns 6)
 */
int msp_v1_encode(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
                  uint8_t *buffer, size_t buffer_cap);

/**
 * Build an MSP v2 frame (direction '<'). `flag` is normally 0.
 *
 * Test vector: cmd = MSP_ATTITUDE (108), flag 0, no payload
 *   -> 24 58 3C 00 6C 00 00 00 D8   (returns 9)
 */
int msp_v2_encode(uint16_t cmd, uint8_t flag, const uint8_t *payload,
                  uint16_t payload_len, uint8_t *buffer, size_t buffer_cap);

/* ------------------------------------------------------------------------ */
/* Layer 3: command-specific encoders                                       */
/* ------------------------------------------------------------------------ */

/**
 * Any v1 request with an empty payload (MSP_STATUS, MSP_ATTITUDE, ...).
 */
int msp_encode_request(msp_cmd_v1_t cmd, uint8_t *buffer, size_t buffer_cap);

/**
 * MSP_SET_RAW_RC: n_channels x uint16 (typically 1000..2000 us).
 * Channel order follows the FC's channel map (Betaflight default AETR:
 * roll, pitch, throttle, yaw, aux1...). 1 <= n_channels <= 18.
 *
 * Test vector: {1500, 1500, 1000, 1500}, n = 4
 *   -> 24 4D 3C 08 C8 DC 05 DC 05 E8 03 DC 05 F2   (returns 14)
 */
int msp_encode_set_raw_rc(const uint16_t *channels, uint8_t n_channels,
                          uint8_t *buffer, size_t buffer_cap);

/**
 * MSP_SET_MOTOR: 8 x uint16 motor values (unused motors = 0).
 * BENCH TESTING ONLY - PROPS OFF.
 */
int msp_encode_set_motor(const uint16_t motors[8], uint8_t *buffer,
                         size_t buffer_cap);

/**
 * MSP2_SENSOR_RANGEFINDER: uint8 quality (0..255) + int32 distance in mm.
 *
 * Test vector: quality 255, distance 850 mm
 *   -> 24 58 3C 00 01 1F 05 00 FF 52 03 00 00 23   (returns 14)
 */
int msp_encode_rangefinder(uint8_t quality, int32_t distance_mm, uint8_t *buffer,
                           size_t buffer_cap);

/**
 * MSP2_SENSOR_OPTIC_FLOW: uint8 quality + int32 motion_x + int32 motion_y.
 */
int msp_encode_optic_flow(uint8_t quality, int32_t motion_x, int32_t motion_y,
                          uint8_t *buffer, size_t buffer_cap);


                          
#ifdef __cplusplus
}
#endif

#endif /* MSP_ENCODER_H */