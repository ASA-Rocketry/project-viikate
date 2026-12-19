#pragma once

#include <stdint.h>
#include <zephyr/kernel.h>

#include "math/linmath.h"

typedef struct {
    uint64_t timestamp_ns;
    int64_t latitude_nano_deg;
    int64_t longitude_nano_deg;
    int32_t altitude_mm;
    uint32_t speed_mm_s;
    uint32_t bearing_milli_deg;
    uint16_t satellites;
    vec3 position_enu; /* metres from first fix: x east, y north, z up */
} gnss_sample_t;

extern struct k_msgq gnss_msgq;

int gnss_init(void);
