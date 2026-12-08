#

```txt
 ████   ███  █████                                      
░░███  ░░░  ░░███                                       
 ░███  ████  ░███████  █████████████    █████  ████████ 
 ░███ ░░███  ░███░░███░░███░░███░░███  ███░░  ░░███░░███
 ░███  ░███  ░███ ░███ ░███ ░███ ░███ ░░█████  ░███ ░███
 ░███  ░███  ░███ ░███ ░███ ░███ ░███  ░░░░███ ░███ ░███
 █████ █████ ████████  █████░███ █████ ██████  ░███████ 
░░░░░ ░░░░░ ░░░░░░░░  ░░░░░ ░░░ ░░░░░ ░░░░░░   ░███░░░  
                                               ░███     
                                               █████    
                                              ░░░░░     
```

A small, hardware-independent C library for building MSP (MultiWii Serial Protocol) frames, v1 and v2.

It was written for the link Coprocessor-FC link, but it contains no hardware code. You pass values in and get bytes out, then send those bytes over UART yourself.

- Plain C99, no dynamic allocation, no dependencies beyond the standard headers
- Caller-owned buffers
- Standard Betaflight/INAV command numbering, so SITL and configurators can be used for testing

## Project layout

```txt
libmsp/
├── CMakeLists.txt
├── include/
│   └── libmsp.h      public API
├── src/
│   └── libmsp.c      implementation
└── test/
    └── *.c           test programs
```

## Usage

```c
#include "libmsp.h"

uint8_t frame[MSP_MAX_FRAME_LEN];

/* Request attitude from the flight controller */
int len = msp_encode_request(MSP_ATTITUDE, frame, sizeof(frame));
if (len < 0) 
{
    /* handle msp_err_t */
} 
else
{
    uart_write(frame, (size_t)len);   /* your own UART function */
}
```

### Return values

Every encode function:

- writes the complete frame into `buffer`,
- returns the number of bytes written (`> 0`) on success,
- returns a negative `msp_err_t` on failure.

All multi-byte payload fields are little-endian.
