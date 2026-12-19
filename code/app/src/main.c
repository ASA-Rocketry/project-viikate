#include <arm_math.h>
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/time_units.h>

#include "buzzer.h"
#include "dsp/controller_functions.h"
#include "dsp/filtering_functions.h"
#include "guidance/filters.h"
#include "guidance/kalman.h"
#include "guidance/pid.h"
#include "logger.h"
#include "math/linmath.h"
#include "math/transformations.h"
#include "persistent_memory.h"
#include "sensors.h"
#include "servo.h"
#include "state_machine.h"

#define IMU_NODE DT_NODELABEL(imu)
#define BAROMETER_NODE DT_NODELABEL(barometer)
#define BATTERY_NODE DT_NODELABEL(battery_voltage)

#define STEP PWM_USEC(10)
#define AVG_COUNT 256

static const struct device *imu = DEVICE_DT_GET(IMU_NODE);
static const struct device *barometer = DEVICE_DT_GET(BAROMETER_NODE);
static const servo_t servo0 = DT_SERVO_GET(DT_NODELABEL(servo0));
static const servo_t servo1 = DT_SERVO_GET(DT_NODELABEL(servo1));
static const servo_t servo2 = DT_SERVO_GET(DT_NODELABEL(servo2));
static const servo_t servo3 = DT_SERVO_GET(DT_NODELABEL(servo3));

enum servo_check_phase {
    SC_IDLE,
    SC_MIN,
    SC_MAX,
    SC_DONE,
};

static enum servo_check_phase sc_phase = SC_IDLE;
static int64_t sc_deadline_ms;

static void servo_set_all(float angle) {
    servo_set_angle(servo0, angle);
    servo_set_angle(servo1, angle);
    servo_set_angle(servo2, angle);
    servo_set_angle(servo3, angle);
}

static bool control_check_step(void) {
    int64_t now = k_uptime_get();

    switch (sc_phase) {
        case SC_IDLE:
            servo_set_all(-90.0f);
            sc_deadline_ms = now + 500;
            sc_phase = SC_MIN;
            break;

        case SC_MIN:
            if (now >= sc_deadline_ms) {
                servo_set_all(90.0f);
                sc_deadline_ms = now + 500;
                sc_phase = SC_MAX;
            }
            break;

        case SC_MAX:
            if (now >= sc_deadline_ms) {
                servo_set_all(0.0f);
                sc_phase = SC_DONE;
            }
            break;

        case SC_DONE:
            return true;
    }
    return false;
}

void print_acceleration(const imu_sample_t *sample) {
    log_info("Acceleration [m/s2]", sample->acceleration);
}

int main(void) {
    // Boot marker: CRIT, so it also lands in crit.txt. code/scripts/read_crit.py
    // looks for it to confirm the board booted.
    log_crit("(half life scientist) everything.. seems to be in order");
    barometer_init(barometer);
    log_info("barometer...", device_is_ready(barometer) ? "ok" : "failed");
    imu_init(imu);
    log_info("imu...", device_is_ready(imu) ? "ok" : "failed");
    rbf_init();
    battery_init();
    buzzer_play_startup();

    imu_sample_t imu_sample;
    barometer_sample_t baro_sample;
    int ret;

    vec3 avg_accel = {0}, avg_gyro = {0};

    vec3 g = {0};

    for (int k_idx = 0; k_idx < AVG_COUNT; ++k_idx) {
        ret = k_msgq_get(&imu_msgq, &imu_sample, K_FOREVER);
        transform_coords(&imu_sample);
        vec3_add(g, g, imu_sample.acceleration);
    }
    vec3_scale(g, g, 1.0f / AVG_COUNT);

    kalman_filter_t k = kalman_init(g);

    for (int k_idx = 0; k_idx < AVG_COUNT; ++k_idx) {
        ret = k_msgq_get(&imu_msgq, &imu_sample, K_FOREVER);
        transform_coords(&imu_sample);
        vec3 a;
        vec3_sub(a, imu_sample.acceleration, g);
        vec3_add(avg_accel, avg_accel, a);
        vec3_add(avg_gyro, avg_gyro, imu_sample.angular_rate);
    }

    vec3_scale(avg_accel, avg_accel, 1.0f / AVG_COUNT);
    vec3_scale(avg_gyro, avg_gyro, 1.0f / AVG_COUNT);

    vec3_dup(k.gyroscope_bias, avg_gyro);
    vec3_dup(k.accelerometer_bias, avg_accel);

    float base_altitude = 0.0f;
    for (int k_idx = 0; k_idx < 8; ++k_idx) {
        ret = k_msgq_get(&barometer_msgq, &baro_sample, K_FOREVER);
        base_altitude += pressure_to_altitude((double)baro_sample.pressure);
    }

    base_altitude *= 1.0f / 8;

    uint32_t loop_counter = 0;
    uint64_t time = 0;
    uint64_t last_roll_update_ns = 0;
    int loops = 0;
    bool controls_checked = false;

    roll_control_reset();

    while (1) {
        uint64_t start = k_ticks_to_ns_floor64(k_uptime_ticks());

        /* Read IMU if data is available */
        while ((ret = k_msgq_get(&imu_msgq, &imu_sample, K_NO_WAIT)) == 0) {
            transform_coords(&imu_sample);
            ekf_predict(&k, imu_sample);
            loops++;
        }

        time += k_ticks_to_ns_floor64(k_uptime_ticks()) - start;

        /* Read barometer if data is available*/
        while ((ret = k_msgq_get(&barometer_msgq, &baro_sample, K_NO_WAIT))
               == 0) {
            float altitude = (float)pressure_to_altitude(baro_sample.pressure)
                - base_altitude;
            k.position[1] = altitude;
        }

        switch (state_machine_update(&k, &imu_sample, controls_checked)) {
            case Boot:
                buzzer_start_periodic(20, 2000);  // 20 sec interval, 2 sec beep
                break;
            case Safe:
                if (!controls_checked && rbf_is_removed()) {
                    controls_checked = control_check_step();
                }
                buzzer_start_periodic(5, 1000);  // 5 sec interval, 1 sec beep
                break;
            case Pad:
                buzzer_start_periodic(1, 250);  // 1 sec interval, 250 ms beep
                break;

            case Launch:
                buzzer_stop_periodic();
                break;

            case Guidance:
                if (loop_counter % 20 == 0) {
                    uint64_t now = k_ticks_to_ns_floor64(k_uptime_ticks());
                    float dt = last_roll_update_ns == 0
                        ? 0.02f
                        : (float)(now - last_roll_update_ns) * 1e-9f;
                    last_roll_update_ns = now;
                    roll_control_update(quat_get_roll(k.orientation), 0.0f, dt);
                }
                break;

            case Fault:
                roll_control_update(0.0f, 0.0f, 0.02f);
                break;

            case Recovery:
                roll_control_update(0.0f, 0.0f, 0.02f);
                // TODO: Activate the recovery device.
                break;

            case Landing:
                // TODO: Save sd-card
                // TODO: Reduce polling rate of sensors?
                // TODO: Wait x minutes and start beeping every y seconds.
                break;

            case Abort:
                buzzer_start_periodic(1, 1000);  // Constant beep
                break;

            default:
                break;
        }

        if (loop_counter % 500 == 0) {
            float total_s = (float)time * 1e-9f;
            log_info(
                "loops",
                loops,
                "total_time",
                total_s,
                "time_per_kalman",
                total_s / (float)(loops > 0 ? loops : 1)
            );
            // Split by hand: a line longer than VIIKATE_LOG_MAX_LINE_LEN
            // stops the simulator and the tests.
            log_info(
                "state pos",
                k.position,
                "vel",
                k.velocity,
                "ori",
                k.orientation
            );
            log_info(
                "state ang_vel",
                k.angular_velocity,
                "g",
                k.gravity,
                "t_last",
                k.last_measurement_timestamp_ns,
                "ns"
            );
            log_info(
                "state acc_bias",
                k.accelerometer_bias,
                "gyro_bias",
                k.gyroscope_bias
            );
            log_info("battery_voltage", battery_read_voltage());
            loops = 0;
        } /* Print state every 500 iterations (~500 ms at 1 kHz) */

        loop_counter++;
        k_sleep(K_MSEC(1));  // 1 kHz update
    }
}