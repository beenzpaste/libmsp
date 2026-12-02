/**
 * @file    msp_encoder.c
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

#include <stddef.h>
#include <stdint.h>
#include "msp_encoder.h"


/* ------------------------------------------------------------------------ */
/* Layer 1: checksums                                                       */
/* ------------------------------------------------------------------------ */
 
uint8_t msp_v1_checksum(uint8_t size, uint8_t cmd, const uint8_t *payload)
{
    uint8_t checksum = size ^ cmd;

    for (uint8_t i = 0; i < size; i++){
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
/* returns length of frame */
int msp_v1_encode(uint8_t cmd, const uint8_t *payload, uint8_t payload_len,
    uint8_t *buffer, size_t buffer_cap)
{
    
    size_t frame_len = MSP_V1_OVERHEAD + payload_len;   /* 6 + payload */

    /* check for errors */
    if (buffer == NULL)                            return MSP_ERR_NULL_PTR;
    if (payload == NULL && payload_len > 0)     return MSP_ERR_NULL_PTR;
    if (buffer_cap < frame_len)                return MSP_ERR_BUFFER_TOO_SMALL;

    buffer[0] = 0x24; /* Header - '$' */
    buffer[1] = 0x4D; /* Header - 'M' */
    buffer[2] = 0x3C; /* '<' direction */
    buffer[3] = payload_len; 
    buffer[4] = cmd; 
    for (uint8_t i = 0; i < payload_len; i++){
        buffer[5+i] = payload[i];
    }
    buffer[5+payload_len] = msp_v1_checksum(payload_len, cmd, payload);

    return (int)frame_len;

}

/* building a general MSP v2 frame with direction '<' */
/* returns length of frame */
int msp_v2_encode(uint16_t cmd, uint8_t flag, const uint8_t *payload,
    uint16_t payload_len, uint8_t *buffer, size_t buffer_cap)
{

    size_t frame_len = MSP_V2_OVERHEAD + payload_len;   /* 9 + payload */

    /* error checks */
    if (buffer == NULL)                            return MSP_ERR_NULL_PTR;
    if (payload == NULL && payload_len > 0)     return MSP_ERR_NULL_PTR;
    if (payload_len > MSP_V2_MAX_PAYLOAD)       return MSP_ERR_PAYLOAD_TOO_BIG;
    if (buffer_cap < frame_len)                return MSP_ERR_BUFFER_TOO_SMALL;


    buffer[0] = MSP_PREAMBLE;
    buffer[1] = MSP_V2_MARKER;
    buffer[2] = MSP_DIR_TO_FC;
    buffer[3] = flag;
    buffer[4] = (uint8_t)(cmd & 0xFF);
    buffer[5] = (uint8_t)(cmd >> 8);
    buffer[6] = (uint8_t)(payload_len & 0xFF);
    buffer[7] = (uint8_t)(payload_len >> 8);
    for(uint16_t i = 0; i < payload_len; i++){
        buffer[8+i] = payload[i];
    }

    /* perform crc for error detection */
    uint8_t crc = 0;
    for(uint16_t i = 3; i < frame_len - 1; i++){
        crc = msp_crc8_dvb_s2(crc, buffer[i]); /* loop from flag to payload */
    }
    
    buffer[8+payload_len] = crc;

    return (int)frame_len;

}

/* pick v1 or v2 at runtime */
int msp_encode(msp_version_t ver, uint16_t cmd, const uint8_t *payload,
    uint16_t payload_len, uint8_t *buffer, size_t buffer_cap)
{
    if (ver == MSP_V1) {
        if (cmd > 0xFF)                         return MSP_ERR_BAD_ARG;
        if (payload_len > MSP_V1_MAX_PAYLOAD)   return MSP_ERR_PAYLOAD_TOO_BIG;
        return msp_v1_encode((uint8_t)cmd, payload, (uint8_t)payload_len,
            buffer, buffer_cap);
    }
    if (ver == MSP_V2) {
        return msp_v2_encode(cmd, 0, payload, payload_len, buffer, buffer_cap);
    }
    return MSP_ERR_BAD_ARG;
}


/* ------------------------------------------------------------------------ */
/* Layer 3: command-specific encoders                                       */
/* ------------------------------------------------------------------------ */

/**
 * Any v1 request with an empty payload (MSP_STATUS, MSP_ATTITUDE, ...).
 */
int msp_encode_request(msp_cmd_v1_t cmd, uint8_t *buffer, size_t buffer_cap)
{

    return msp_v1_encode(cmd, NULL, 0, 
        buffer, buffer_cap);
}

/* ID: 200; to FC; 1 field; 8 rc chan */
int msp_encode_set_raw_rc(const uint16_t *channels, uint8_t n_channels,
    uint8_t *buffer, size_t buffer_cap)
{

    /* check for channel size */
    if (channels == NULL || n_channels < 1 || n_channels > MSP_MAX_RC_CHANNELS)  
                            return MSP_ERR_BAD_ARG;

    uint8_t payload[2*MSP_MAX_RC_CHANNELS]; /* twice the size of max channel size */
    for (uint16_t i = 0; i < n_channels; i++){
        payload[2 * i] = (uint8_t)(channels[i] & 0xFF);
        payload[2 * i+1] = (uint8_t)(channels[i] >> 8);
    }
    return msp_v1_encode(MSP_SET_RAW_RC, payload, 2*n_channels, buffer, buffer_cap);
}

/* ID: 214; to FC; 1 field; propBalance */
/* each motor value is U16; unused motors = 0 */
/* there are 8 max motors (MSP_MAX_MOTORS == 8) */
int msp_encode_set_motor(const uint16_t motors[8], uint8_t *buffer,
    size_t buffer_cap)
{

    if (motors == NULL)     return MSP_ERR_NULL_PTR;

    /* place only defined motors into array */
    uint8_t payload[2 * MSP_MAX_MOTORS];
    for(uint8_t i = 0; i < MSP_MAX_MOTORS; i++){
        payload[2 * i] = (uint8_t)(motors[i] & 0xFF);
        payload[2 * i+1] = (uint8_t)(motors[i] >> 8);
    }

    return msp_v2_encode(MSP_SET_MOTOR, 0, payload, 2 * MSP_MAX_MOTORS, buffer, buffer_cap);
}
                          
/* ID: 0x1F01; to FC; 2 fields; U8 quality + I32 distance (mm) */
int msp_encode_rangefinder(uint8_t quality, int32_t distance_mm,
    uint8_t *buffer, size_t buffer_cap)
{
    uint8_t payload[5];
    uint32_t d = (uint32_t)distance_mm;   /* shift as unsigned: same bits, safe to shift */

    payload[0] = quality;
    payload[1] = (uint8_t)(d & 0xFF);     /* byte 0 (lowest) */
    payload[2] = (uint8_t)(d >> 8);       /* byte 1 */
    payload[3] = (uint8_t)(d >> 16);      /* byte 2 */
    payload[4] = (uint8_t)(d >> 24);      /* byte 3 (highest) */

    return msp_v2_encode(MSP2_SENSOR_RANGEFINDER, 0, payload, 5, buffer, buffer_cap);
}

/**************************************** */
/*  INAV code below:  */ 
/**************************************** */
// int msp_encode_optic_flow(uint8_t quality, int32_t motion_x, int32_t motion_y,
//     uint8_t *buffer, size_t buffer_cap)
// {
    
// }
                        
// /* ID: 0x1F02; to FC; 3 fields; U8 quality + I32 motion_x + I32 motion_y */
// int msp_encode_optic_flow(uint8_t quality, int32_t motion_x, int32_t motion_y,
//     uint8_t *buffer, size_t buffer_cap)
// {
//     uint8_t payload[9];
//     uint32_t x = (uint32_t)motion_x;      /* shift as unsigned: same bits, safe to shift */
//     uint32_t y = (uint32_t)motion_y;

//     payload[0] = quality;
//     payload[1] = (uint8_t)(x & 0xFF);
//     payload[2] = (uint8_t)(x >> 8);
//     payload[3] = (uint8_t)(x >> 16);
//     payload[4] = (uint8_t)(x >> 24);
//     payload[5] = (uint8_t)(y & 0xFF);
//     payload[6] = (uint8_t)(y >> 8);
//     payload[7] = (uint8_t)(y >> 16);
//     payload[8] = (uint8_t)(y >> 24);

//     return msp_v2_encode(MSP2_SENSOR_OPTIC_FLOW, 0, payload, 9, buffer, buffer_cap);
// }

/* ID: 202; to FC; U8 P, I, D repeated for ROLL, PITCH, YAW, LEVEL, MAG */
/* pid[] = {rollP, rollI, rollD, pitchP, pitchI, pitchD, ..., magP, magI, magD} */
int msp_encode_set_pid(const uint8_t pid[3 * MSP_PID_ITEM_COUNT],
    uint8_t *buffer, size_t buffer_cap)
{
    if (pid == NULL)        return MSP_ERR_NULL_PTR;

    return msp_v1_encode(MSP_SET_PID, pid, 3 * MSP_PID_ITEM_COUNT, buffer, buffer_cap);
}

/* ID: 99; to FC; U8 disable_arming + U8 disable_runaway_takeoff */
int msp_encode_set_arming_disabled(uint8_t disable_arming,
    uint8_t disable_runaway_takeoff, uint8_t *buffer, size_t buffer_cap)
{
    uint8_t payload[2];
    payload[0] = disable_arming ? 1 : 0;
    payload[1] = disable_runaway_takeoff ? 1 : 0;
    return msp_v1_encode(MSP_SET_ARMING_DISABLED, payload, 2, buffer, buffer_cap);
}

/* ID: 68; to FC; U8 reboot mode */
int msp_encode_reboot(msp_reboot_mode_t mode, uint8_t *buffer, size_t buffer_cap)
{
    if (mode > MSP_REBOOT_BOOTLOADER_FLASH)     return MSP_ERR_BAD_ARG;

    uint8_t payload[1] = { (uint8_t)mode };
    return msp_v1_encode(MSP_REBOOT, payload, 1, buffer, buffer_cap);
}

/* ID: 210; to FC; U8 index (bit 7 set = rate profile) */
int msp_encode_select_setting(uint8_t index, uint8_t rate_profile,
    uint8_t *buffer, size_t buffer_cap)
{
    if (index > 0x7F)       return MSP_ERR_BAD_ARG;

    uint8_t payload[1] = { (uint8_t)(rate_profile ? (index | 0x80) : index) };
    return msp_v1_encode(MSP_SELECT_SETTING, payload, 1, buffer, buffer_cap);
}

/* ID: 239; to FC; S16 pitch + S16 roll */
int msp_encode_set_acc_trim(int16_t pitch, int16_t roll, uint8_t *buffer,
    size_t buffer_cap)
{
    uint8_t payload[4];
    uint16_t p = (uint16_t)pitch;         /* same bits as unsigned */
    uint16_t r = (uint16_t)roll;

    payload[0] = (uint8_t)(p & 0xFF);
    payload[1] = (uint8_t)(p >> 8);
    payload[2] = (uint8_t)(r & 0xFF);
    payload[3] = (uint8_t)(r >> 8);
    return msp_v1_encode(MSP_SET_ACC_TRIM, payload, 4, buffer, buffer_cap);
}

/* ID: 11; to FC; up to 16 chars, no terminator */
int msp_encode_set_name(const char *name, uint8_t *buffer, size_t buffer_cap)
{
    if (name == NULL)       return MSP_ERR_NULL_PTR;

    uint8_t len = 0;
    while (name[len] != '\0'){
        if (len == MSP_MAX_NAME_LEN)    return MSP_ERR_PAYLOAD_TOO_BIG;
        len++;
    }
    return msp_v1_encode(MSP_SET_NAME, (const uint8_t *)name, len, buffer, buffer_cap);
}

/* IDs: 205, 206, 250; to FC; no payload */
int msp_encode_acc_calibration(uint8_t *buffer, size_t buffer_cap)
{
    return msp_encode_request(MSP_ACC_CALIBRATION, buffer, buffer_cap);
}

int msp_encode_mag_calibration(uint8_t *buffer, size_t buffer_cap)
{
    return msp_encode_request(MSP_MAG_CALIBRATION, buffer, buffer_cap);
}

int msp_encode_eeprom_write(uint8_t *buffer, size_t buffer_cap)
{
    return msp_encode_request(MSP_EEPROM_WRITE, buffer, buffer_cap);
}