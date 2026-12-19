#include "gnss.h"

#include <errno.h>
#include <math.h>
#include <stdalign.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/kernel.h>

#include "logger.h"

#define GNSS_QUEUE_SIZE 8
#define EARTH_RADIUS_M 6371000.0
#define DEG_TO_RAD 0.017453292519943295
#define NANO_TO_UNIT 1e-9
#define MILLI_TO_UNIT 1e-3

K_MSGQ_DEFINE(
    gnss_msgq,
    sizeof(gnss_sample_t),
    GNSS_QUEUE_SIZE,
    alignof(gnss_sample_t)
);

#define GNSS_MODEM DEVICE_DT_GET(DT_ALIAS(gnss))

#if defined(CONFIG_GNSS) && DT_HAS_ALIAS(gnss)

static bool origin_set;
static double origin_lat_rad;
static double origin_lon_rad;
static double origin_alt_m;

static void
gnss_data_cb(const struct device *dev, const struct gnss_data *data) {
    ARG_UNUSED(dev);

    if (data->info.fix_status == GNSS_FIX_STATUS_NO_FIX) {
        return;
    }

    const double lat_deg = (double)data->nav_data.latitude * NANO_TO_UNIT;
    const double lon_deg = (double)data->nav_data.longitude * NANO_TO_UNIT;
    const double alt_m = (double)data->nav_data.altitude * MILLI_TO_UNIT;
    const double lat_rad = lat_deg * DEG_TO_RAD;
    const double lon_rad = lon_deg * DEG_TO_RAD;

    /* ENU is relative to the first valid fix, which is the pad at boot. */
    if (!origin_set) {
        origin_lat_rad = lat_rad;
        origin_lon_rad = lon_rad;
        origin_alt_m = alt_m;
        origin_set = true;
    }

    const double east =
        (lon_rad - origin_lon_rad) * cos(origin_lat_rad) * EARTH_RADIUS_M;
    const double north = (lat_rad - origin_lat_rad) * EARTH_RADIUS_M;
    const double up = alt_m - origin_alt_m;
    vec3 position_enu = {(float)east, (float)north, (float)up};
    const double speed_m_s = (double)data->nav_data.speed * MILLI_TO_UNIT;

    gnss_sample_t sample = {
        .timestamp_ns = k_ticks_to_ns_floor64(k_uptime_ticks()),
        .latitude_nano_deg = data->nav_data.latitude,
        .longitude_nano_deg = data->nav_data.longitude,
        .altitude_mm = data->nav_data.altitude,
        .speed_mm_s = data->nav_data.speed,
        .bearing_milli_deg = data->nav_data.bearing,
        .satellites = data->info.satellites_cnt,
    };
    vec3_dup(sample.position_enu, position_enu);

    log_info("GNSS lat", lat_deg, "lon", lon_deg, "alt_m", alt_m);
    log_info(
        "GNSS enu_m",
        position_enu,
        "speed_m_s",
        speed_m_s,
        "sats",
        (int)data->info.satellites_cnt
    );

    if (k_msgq_put(&gnss_msgq, &sample, K_NO_WAIT) != 0) {
        k_msgq_purge(&gnss_msgq);
        (void)k_msgq_put(&gnss_msgq, &sample, K_NO_WAIT);
    }
}

GNSS_DATA_CALLBACK_DEFINE(GNSS_MODEM, gnss_data_cb);

#endif

int gnss_init(void) {
#if defined(CONFIG_GNSS) && DT_HAS_ALIAS(gnss)
    if (!device_is_ready(GNSS_MODEM)) {
        return -ENODEV;
    }
    return 0;
#else
    return -ENODEV;
#endif
}
