#include "sensors.h"

#include <stdalign.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/atomic.h>

#include "logger.h"
#include "math/linmath.h"
#include "zephyr/device.h"
#include "zephyr/kernel.h"

#define IMU_QUEUE_SIZE 64

#define TASK_BAROMETER_READ_STACK_SIZE 4096
#define BAROMETER_QUEUE_SIZE 16
#define BAROMETER_TASK_FREQUENCY_HZ 10
#define BAROMETER_TASK_PERIOD (1000 / BAROMETER_TASK_FREQUENCY_HZ)

#define TASK_RBF_STACK_SIZE 1024
#define RBF_TASK_PERIOD_MS 25
#define RBF_SWITCH_SAMPLES \
    50  // Similar consequent samples required. Avoid switch bounce.

#define TASK_BATTERY_STACK_SIZE 1024
#define BATTERY_TASK_PERIOD_MS 1000
#define BATTERY_DIVIDER_RATIO \
    ((56000.0f + 33000.0f) / 33000.0f)  // Ohms. (R12 + R13) / R13

#define TASK_BAROMETER_READ_PRIORITY 1
#define TASK_RBF_PRIORITY 2
#define TASK_BATTERY_PRIORITY 3

#define BAROMETER_NODE DT_NODELABEL(barometer)
static const struct device *barometer = DEVICE_DT_GET(BAROMETER_NODE);

K_MSGQ_DEFINE(
    imu_msgq,
    sizeof(imu_sample_t),
    IMU_QUEUE_SIZE,
    alignof(imu_sample_t)
);

K_MSGQ_DEFINE(
    barometer_msgq,
    sizeof(barometer_sample_t),
    BAROMETER_QUEUE_SIZE,
    alignof(barometer_sample_t)
);

static void imu_trigger_handler(
    const struct device *dev,
    const struct sensor_trigger *trig
) {
    struct sensor_value accel[3];
    struct sensor_value gyro[3];
    int rc;

    rc = sensor_sample_fetch(dev);
    if (rc) {
        return;  // or count errors
    }

    rc = sensor_channel_get(dev, SENSOR_CHAN_ACCEL_XYZ, accel);
    if (rc)
        return;

    rc = sensor_channel_get(dev, SENSOR_CHAN_GYRO_XYZ, gyro);
    if (rc)
        return;

    imu_sample_t s;
    s.timestamp_ns = k_ticks_to_ns_floor64(k_uptime_ticks());

    vec3 acceleration = {
        sensor_value_to_float(&accel[0]),
        sensor_value_to_float(&accel[1]),
        sensor_value_to_float(&accel[2])
    };

    vec3 angular_acceleration = {
        sensor_value_to_float(&gyro[0]),
        sensor_value_to_float(&gyro[1]),
        sensor_value_to_float(&gyro[2])
    };

    vec3_dup(s.acceleration, acceleration);
    vec3_dup(s.angular_rate, angular_acceleration);

    // DDR(Jozef): this drops the old sample if we run out of space which should be fine for the IMU
    while (k_msgq_put(&imu_msgq, &s, K_NO_WAIT) != 0) {
        k_msgq_purge(&imu_msgq);
    }
}

int imu_init(const struct device *imu) {
    int ret;

    ret = device_is_ready(imu);
    if (ret == 0) {
        log_crit("IMU is not ready");
        return ret;
    }

    struct sensor_trigger trig = {
        .type = SENSOR_TRIG_DATA_READY,
        .chan = SENSOR_CHAN_ACCEL_XYZ,
    };

    ret = sensor_trigger_set(imu, &trig, imu_trigger_handler);
    if (ret != 0) {
        log_crit("IMU trigger set failed:", ret);
        return ret;
    }

    log_info("IMU initialized");

    return 0;
}

void task_barometer_read(void *arg1, void *arg2, void *arg3) {
    struct device *barometer = *(struct device **)arg1;
    (void)arg2;
    (void)arg3;

    // Failures are retried every millisecond: log when they start and when
    // the barometer recovers, not every retry.
    bool failing = false;

    while (1) {
        uint64_t start_time = k_uptime_get();

        int rc;

        rc = sensor_sample_fetch(barometer);
        if (rc) {
            if (!failing) {
                log_warn("Barometer fetch failed:", rc);
                failing = true;
            }
            k_msleep(1);
            continue;
        }

        struct sensor_value pressure;
        struct sensor_value temperature;
        rc = sensor_channel_get(barometer, SENSOR_CHAN_PRESS, &pressure);
        rc = sensor_channel_get(
            barometer,
            SENSOR_CHAN_AMBIENT_TEMP,
            &temperature
        );
        if (rc) {
            if (!failing) {
                log_warn("Barometer decode failed:", rc);
                failing = true;
            }
            k_msleep(1);
            continue;
        }

        if (failing) {
            log_info("Barometer recovered");
            failing = false;
        }

        uint64_t elapsed = k_uptime_get() - start_time;

        barometer_sample_t s = {
            .timestamp_ns = k_ticks_to_ns_floor64(k_uptime_ticks()),
            .pressure = sensor_value_to_float(&pressure),
            .temperature = sensor_value_to_float(&temperature)
        };

        k_msgq_put(&barometer_msgq, &s, K_NO_WAIT);

        if (elapsed < BAROMETER_TASK_PERIOD) {
            k_msleep(BAROMETER_TASK_PERIOD - elapsed);
        }
    }
}

K_THREAD_DEFINE(
    task_barometer_read_thread_id,
    TASK_BAROMETER_READ_STACK_SIZE,
    task_barometer_read,
    &barometer,
    NULL,
    NULL,
    TASK_BAROMETER_READ_PRIORITY,
    0,
    0
);

int barometer_init(const struct device *barometer) {
    int ret;

    ret = device_is_ready(barometer);
    if (ret == 0) {
        log_warn("Barometer is not ready, retrying");
        k_msleep(10);
        device_init(barometer);
        ret = device_is_ready(barometer);
        return ret;
    }

    log_info("Barometer initialized");

    return 0;
}

static const struct gpio_dt_spec rbf = GPIO_DT_SPEC_GET(DT_ALIAS(rbf), gpios);

static bool rbf_removed = false;
static bool rbf_last_raw = false;
static int rbf_same_count = 0;

static bool rbf_read_raw(void) {
    int v = gpio_pin_get_dt(&rbf);
    if (v < 0) {
        return false;
    }
    return v == 0;
}

int rbf_init(void) {
    int ret;

    if (!gpio_is_ready_dt(&rbf)) {
        printk("RBF gpio not ready\n");
        return 0;
    }

    ret = gpio_pin_configure_dt(&rbf, GPIO_INPUT);
    if (ret != 0) {
        printk("RBF configure failed\n");
        return 0;
    }

    k_busy_wait(2000);  // Time for pull up to settle
    rbf_removed = rbf_read_raw();
    rbf_last_raw = rbf_removed;

    printk("RBF initialized successfully\n");

    return ret;
}

static void rbf_update(void) {
    bool raw = rbf_read_raw();

    if (raw == rbf_last_raw) {
        if (rbf_same_count < RBF_SWITCH_SAMPLES) {
            rbf_same_count++;
        }
    } else {
        rbf_last_raw = raw;
        rbf_same_count = 1;
    }

    if (raw != rbf_removed && rbf_same_count >= RBF_SWITCH_SAMPLES) {
        rbf_removed = raw;
    }
}

bool rbf_is_removed(void) {
    return rbf_removed;
}

static void task_rbf(void *arg1, void *arg2, void *arg3) {
    (void)arg1;
    (void)arg2;
    (void)arg3;

    while (1) {
        rbf_update();
        k_msleep(RBF_TASK_PERIOD_MS);
    }
}

K_THREAD_DEFINE(
    task_rbf_thread_id,
    TASK_RBF_STACK_SIZE,
    task_rbf,
    NULL,
    NULL,
    NULL,
    TASK_RBF_PRIORITY,
    0,
    0
);

static const struct adc_dt_spec battery_adc =
    ADC_DT_SPEC_GET(DT_NODELABEL(battery_voltage));

static atomic_t battery_voltage_mv = ATOMIC_INIT(0);
static atomic_t battery_sample_time_ms = ATOMIC_INIT(0);

// ADC pin voltage in millivolts after the divider. Failures indicate 0V.
static int32_t battery_sample_millivolts(void) {
    int16_t raw;
    int32_t millivolts;
    int ret;

    struct adc_sequence sequence = {
        .buffer = &raw,
        .buffer_size = sizeof(raw),
    };

    ret = adc_sequence_init_dt(&battery_adc, &sequence);
    if (ret != 0) {
        return 0;
    }

    ret = adc_read(battery_adc.dev, &sequence);
    if (ret != 0) {
        return 0;
    }

    millivolts = raw;
    ret = adc_raw_to_millivolts_dt(&battery_adc, &millivolts);
    if (ret != 0) {
        return 0;
    }

    return (int32_t)(millivolts * BATTERY_DIVIDER_RATIO);
}

static void task_battery(void *arg1, void *arg2, void *arg3) {
    (void)arg1;
    (void)arg2;
    (void)arg3;

    while (1) {
        atomic_set(&battery_voltage_mv, battery_sample_millivolts());
        atomic_set(
            &battery_sample_time_ms,
            (atomic_val_t)(uint32_t)k_uptime_get()
        );
        k_msleep(BATTERY_TASK_PERIOD_MS);
    }
}

K_THREAD_DEFINE(
    task_battery_thread_id,
    TASK_BATTERY_STACK_SIZE,
    task_battery,
    NULL,
    NULL,
    NULL,
    TASK_BATTERY_PRIORITY,
    0,
    SYS_FOREVER_MS  // battery_init() starts this after ADC is ready.
);

int battery_init(void) {
    int ret;

    if (!adc_is_ready_dt(&battery_adc)) {
        return -1;
    }

    ret = adc_channel_setup_dt(&battery_adc);
    if (ret != 0) {
        log_info("Battery ADC channel setup failed...", "%d\n", ret);
        return ret;
    }

    k_thread_start(task_battery_thread_id);

    return 0;
}

// Last sampled battery voltage in volts
float battery_read_voltage(void) {
    return (float)atomic_get(&battery_voltage_mv) * 1e-3f;
}
