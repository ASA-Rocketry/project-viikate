#include "state_machine.h"

#include <assert.h>
#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/time_units.h>

#include "guidance/kalman.h"
#include "persistent_memory.h"

#define GYRO_BIAS_MAX 1.0f  // rad/s
#define ACCELERATION_BIAS_MAX 0.5f  // m/s^2
#define MAX_SPEED_LIMIT \
    300.0f  // m/s (Above this the speed is considered too high)
#define LAUNCH_ACCEL_THRESHOLD \
    10.0f  // m/s^2 (Absolute value excluding gravity)
#define LAUNCH_ALT_THRESHOLD 25.0f  // meters (Above launch pad)
#define LAUNCH_CONFIRM_TIME \
    0.5f  // seconds (How long launch conditions must apply)
#define GUIDANCE_ALT_START 30.0f  // meters (Above launch pad)
#define RECOVERY_DEPLOYMENT_TIME \
    20.0f  // s (When recovery is forced after launch. Should be apogee + some margin)
#define MAX_FLIGHT_TIME \
    240.0f  // s (When landing is forced after launch. Should be absolute max flight time + some margin)
#define CHECKLIST_TIMEOUT \
    60.0f  // s (Failing the checklist for this long aborts the launch)
#define FAULT_CONFIRMATION_TIME \
    1.0f  // s (Fault must be active for this long to become active)
#define LANDING_ALTITUDE_TOLERANCE \
    0.25f  // m (How much altitude can fluctuate in landing state)
#define LANDING_STABLE_TIME \
    5.0f  // s (How long altitude should stay within tolerance for landing to be detected)
#define LANDING_SPEED_TOLERANCE \
    0.5f  // m/s (How much speed can fluctuate in landing state)
#define BATTERY_VOLTAGE_MIN 4.5f  // v
#define GRAVITY_NOMINAL 9.81f  // m/s^2
#define MAX_VEHICLE_TILT \
    45  // Degrees (How much the vehicle is allowed to tilt at the launch pad from its vertical position)

static_assert(GYRO_BIAS_MAX > 0.0f, "Gyro bias max must be positive!");
static_assert(
    ACCELERATION_BIAS_MAX > 0.0f,
    "Acceleration bias max must be positive!"
);
static_assert(MAX_SPEED_LIMIT > 0.0f, "Max speed must be positive!");
static_assert(
    LAUNCH_ACCEL_THRESHOLD > GRAVITY_NOMINAL,
    "Launch acceleration threshold must exceed 1G!"
);
static_assert(
    LAUNCH_ALT_THRESHOLD < GUIDANCE_ALT_START,
    "Launch altitude threshold must be less than guidance start altitude!"
);
static_assert(
    RECOVERY_DEPLOYMENT_TIME < MAX_FLIGHT_TIME,
    "Recovery activation time must be less than total flight time!"
);
static_assert(CHECKLIST_TIMEOUT > 0.0f, "Checklist timeout must be positive!");
static_assert(
    FAULT_CONFIRMATION_TIME > 0.0f,
    "Fault confirmation time must be positive!"
);
static_assert(
    LANDING_ALTITUDE_TOLERANCE > 0.0f,
    "Landing altitude tolerance must be positive!"
);
static_assert(
    LANDING_STABLE_TIME > 0.0f,
    "Landing stable time must be positive!"
);
static_assert(
    LANDING_SPEED_TOLERANCE > 0.0f,
    "Landing speed tolerance must be positive!"
);

// Helpers
static float norm3(const float v[3]) {
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static float norm4(const float v[4]) {
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3]);
}

static bool pad_orientation_check(const kalman_filter_t *k) {
    const float q_norm = norm4(k->orientation);

    if (!isfinite(q_norm) || q_norm < 0.95f || q_norm > 1.05f) {
        return false;
    }

    quat normalized;
    for (int i = 0; i < 4; ++i) {
        normalized[i] = k->orientation[i] / q_norm;
    }

    const vec3 local_orientation = {0.0f, 0.0f, 1.0f};
    vec3 world_orientation;
    quat_mul_vec3(world_orientation, normalized, local_orientation);

    return isfinite(world_orientation[2])
        && world_orientation[2]
        >= cosf(MAX_VEHICLE_TILT * 0.01745329f);  // Deg -> Rad conversion
}

static state_machine machine = {
    .current_state = Boot,
    .previous_state = Boot,
};
static bool boot_handled = false;

// Each check checks if it is possible to move to the state.
// Ex. pad_check passed -> can move to pad state.

static bool safe_check(const imu_sample_t *is) {
    return fabsf(norm3(is->acceleration) - GRAVITY_NOMINAL)
        < LAUNCH_ACCEL_THRESHOLD
        && !rbf_is_removed()
        && k_ticks_to_ns_floor64(k_uptime_ticks()) * 1e-9f
        > 5.0f;  // Stabilizing after boot for 5s before system can proceed
}

static bool pad_check(const kalman_filter_t *k, bool controls_checked) {
    if (!rbf_is_removed()) {
        machine.checklist_time = 0;
        return false;
    }
    if (machine.checklist_time == 0) {
        machine.checklist_time = k_ticks_to_ns_floor64(k_uptime_ticks());
    }
    if (!(norm3(k->accelerometer_bias) <= ACCELERATION_BIAS_MAX)
        || !(norm3(k->gyroscope_bias) <= GYRO_BIAS_MAX)) {  // Bias check
        printk("IMU BIAS TOO HIGH");
        return false;
    }
    if (fabsf(k->gravity - GRAVITY_NOMINAL) > 0.5f) {  // Gravity check
        printk("GRAVITY ESTIMATE WRONG");
        return false;
    }
    if (!pad_orientation_check(k)) {  // Orientation check
        printk("ORIENTATION FAIL");
        return false;
    }
    if (battery_read_voltage() < BATTERY_VOLTAGE_MIN) {  // Battery check
        printk("BATTERY FAIL");
        return false;
    }

    if (0) {  // TODO: Sd card check
        printk("SD CARD FAIL");
        return false;
    }

    if (!controls_checked) {
        return false;
    }

    return true;
}

static bool launch_check(const kalman_filter_t *k, const imu_sample_t *is) {
    const int64_t now_ns = k_ticks_to_ns_floor64(k_uptime_ticks());
    static int64_t start_time = 0;

    if ((k->position[2] > machine.pad_altitude + LAUNCH_ALT_THRESHOLD)
        && fabsf(norm3(is->acceleration) - GRAVITY_NOMINAL)
            > LAUNCH_ACCEL_THRESHOLD) {
        if (!machine.launch_timer_running) {
            machine.launch_timer_running = true;
            start_time = now_ns;
        }
    } else {
        machine.launch_timer_running = false;
        return false;
    }

    return (
        (now_ns - start_time) * 1e-9f >= LAUNCH_CONFIRM_TIME
    );  // Avoids unintended activation from bumps.
}

static bool guidance_check(const kalman_filter_t *k) {
    return (k->position[2] > machine.pad_altitude + GUIDANCE_ALT_START);
}

static bool fault_check(const kalman_filter_t *k, const imu_sample_t *is) {
    // Finite values:
    for (int i = 0; i < 3; i++) {
        if (!isfinite(k->position[i]) || !isfinite(k->velocity[i])
            || !isfinite(k->angular_velocity[i])
            || !isfinite(k->accelerometer_bias[i])
            || !isfinite(k->gyroscope_bias[i])) {
            return true;
        }
    }
    if (!isfinite(k->orientation[0]) || !isfinite(k->orientation[1])
        || !isfinite(k->orientation[2]) || !isfinite(k->orientation[3])
        || !isfinite(k->gravity)) {
        return true;
    }

    // Quaternion scale:
    float qnormalized = norm4(k->orientation);
    if (qnormalized < 0.95f || qnormalized > 1.05f) {
        return true;
    }

    // Time from last measurement:
    if (machine.current_state > Safe
        && (k->last_measurement_timestamp_ns != 0
            && (k_ticks_to_ns_floor64(k_uptime_ticks())
                - k->last_measurement_timestamp_ns)
                > 100000000ULL)) {  // Must measure atleast every 100 ms. TODO: Replace with watchdog?
        return true;
    }

    // Speed reasonable:
    if (machine.current_state >= Launch
        && norm3(k->velocity) > MAX_SPEED_LIMIT) {
        return true;
    }

    return false;
}

static bool recovery_check(const kalman_filter_t *k) {
    const int64_t now_ns = k_ticks_to_ns_floor64(k_uptime_ticks());
    static int64_t start_time = 0;
    static bool timing_active = false;

    if ((k->position[2] > (machine.pad_altitude + LAUNCH_ALT_THRESHOLD)
         && k->velocity[2] < 0.0f)) {
        if (!timing_active) {
            timing_active = true;
            start_time = now_ns;
        }
    } else {
        timing_active = false;
        return false;
    }
    return (
        (now_ns - start_time) >= 1000000000LL
    );  // Recovery activates when conditions apply for 1 second (10^9 ns)
}

static bool landing_check(const kalman_filter_t *k) {
    const int64_t now_ns = k_ticks_to_ns_floor64(k_uptime_ticks());
    const float altitude = k->position[2];
    const bool moved = fabsf(altitude - machine.landing_reference_altitude)
            > LANDING_ALTITUDE_TOLERANCE
        || norm3(k->velocity) > LANDING_SPEED_TOLERANCE;

    if (machine.landing_stable_since == 0 || moved) {
        machine.landing_reference_altitude = altitude;
        machine.landing_stable_since = now_ns;
        return false;
    }
    // Confirm landing only after altitude has remained stable and total speed is sufficiently low
    else if ((now_ns - machine.landing_stable_since) * 1e-9f
                 >= LANDING_STABLE_TIME
             && norm3(k->velocity) < LANDING_SPEED_TOLERANCE) {
        return true;
    }
    return false;
}

static void entry_action(
    const FLIGHTSTATE entered_state,
    const kalman_filter_t *k,
    const int64_t now_ns
) {
    switch (entered_state) {
        case Safe:
            break;
        case Pad:
            machine.pad_altitude = (float)k->position[2];
            break;
        case Launch:
            if (machine.liftoff_time == 0) {
                machine.liftoff_time = now_ns
                    - (int64_t)(LAUNCH_CONFIRM_TIME
                                * 1e+9f);  // Subtract launch check confirmation time
            }
            break;
        case Guidance:
            break;
        case Recovery:
            break;
        case Landing:
            break;
        case Fault:
            break;
        case Abort:
            break;
        default:
            break;
    }

    // Flight critical information to persistent memory TODO: Update more often. Now this is updated only at each state transition which can be too rarely.
    if (machine.liftoff_time != 0) {
        flight_record r = {
            .state = entered_state,
            .pad_altitude = machine.pad_altitude,
            .flight_time_s = (now_ns - machine.liftoff_time) * 1e-9f,
        };
        persist_write(PERSIST_ID_STATE, &r, sizeof(r));
    }
}

FLIGHTSTATE state_machine_update(
    const kalman_filter_t *k,
    const imu_sample_t *is,
    bool controls_checked
) {
    const int64_t now_ns = k_ticks_to_ns_floor64(k_uptime_ticks());
    const int64_t flight_time_ns =
        machine.liftoff_time == 0 ? 0 : now_ns - machine.liftoff_time;

    FLIGHTSTATE temp_state = machine.current_state;
    switch (machine.current_state) {
        case Boot:
            if (!boot_handled) {
                boot_handled = true;
                flight_record r;
                if (persist_read(PERSIST_ID_STATE, &r, sizeof(r))) {
                    if (!rbf_is_removed()) {  // Normal boot
                        r.state = Boot;
                        persist_write(
                            PERSIST_ID_STATE,
                            &r,
                            sizeof(r)
                        );  // Write here because there is no boot entry action
                    } else if (r.state != Boot && r.state != Abort
                               && r.state
                                   != Landing) {  // Inflight boot. Previous state is returned and fault activated.
                        int64_t liftoff =
                            now_ns - (int64_t)llrintf(r.flight_time_s * 1e9f);
                        machine.liftoff_time = (liftoff == 0) ? 1 : liftoff;
                        machine.pad_altitude = r.pad_altitude;
                        machine.previous_state = r.state;
                        machine.current_state = Fault;
                        temp_state = r.state;
                        break;
                    }
                }
            }
            if (safe_check(is)) {
                machine.current_state = Safe;
            }
            break;
        case Safe:
            if (pad_check(k, controls_checked)) {
                machine.current_state = Pad;
            } else if (machine.checklist_time != 0
                       && (now_ns - machine.checklist_time) * 1e-9f
                           >= CHECKLIST_TIMEOUT) {
                machine.current_state = Abort;
            }
            break;
        case Pad:
            if (launch_check(k, is)) {
                machine.current_state = Launch;
            } else if (!rbf_is_removed()) {
                machine.launch_timer_running =
                    false;  // On next launch check the timing condition starts from 0.
                machine.current_state = Safe;
            }
            break;
        case Launch:
            if (guidance_check(k)) {
                machine.current_state = Guidance;
            }
            break;
        case Guidance:
            if (recovery_check(k)) {
                machine.current_state = Recovery;
            }
            break;
        case Recovery:
            if (landing_check(k)) {
                machine.current_state = Landing;
            }
            break;
        case Landing:
            break;
        case Fault:  // Vehicle is made safe. Never return to guidance in flight when a fault is detected!
            if (flight_time_ns == 0
                && fabsf(norm3(is->acceleration) - GRAVITY_NOMINAL)
                    < LAUNCH_ACCEL_THRESHOLD) {
                machine.current_state = Abort;
            } else if (flight_time_ns != 0 && recovery_check(k)) {
                machine.current_state = Recovery;
            }  // Only activate recovery when speed allows
            break;
        case Abort:
            break;
        default:
            machine.current_state = Fault;
            break;
    }

    // Time based transitions:
    if (machine.current_state == Launch || machine.current_state == Guidance
        || machine.current_state == Recovery
        || machine.current_state == Fault) {
        if (flight_time_ns >= (int64_t)(MAX_FLIGHT_TIME * 1e9f)) {
            machine.current_state = Landing;
        } else if (flight_time_ns
                   >= (int64_t)(RECOVERY_DEPLOYMENT_TIME * 1e9f)) {
            machine.current_state = Recovery;
        }
    }

    if (machine.current_state != Fault && machine.current_state != Abort
        && machine.current_state != Safe && machine.current_state != Boot
        && machine.current_state != Recovery
        && machine.current_state
            != Landing) {  // Safe and terminal states never go to fault.
        if (fault_check(k, is)) {
            if (machine.fault_activation_time == 0) {
                machine.fault_activation_time = now_ns;
            } else if ((now_ns - machine.fault_activation_time) * 1e-9f
                       >= FAULT_CONFIRMATION_TIME) {
                machine.previous_state = machine.current_state;
                machine.current_state = Fault;
            }
        } else {
            machine.fault_activation_time =
                0;  // Fault disappeared. Reset time.
        }
    } else {
        machine.fault_activation_time =
            0;  // No fault checking necessary in current state. Reset time.
    }

    if (machine.current_state != temp_state) {
        machine.previous_state = temp_state;
        entry_action(machine.current_state, k, now_ns);
    }

    return machine.current_state;
}
