#include "buzzer.h"

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/buzzer.h>
#include <zephyr/kernel.h>

static const struct device *const buzzer = DEVICE_DT_GET(DT_ALIAS(buzzer));
static uint32_t current_duration_ms;
static uint32_t current_interval_sec;
static bool periodic_running;

static void beep_work_handler(struct k_work *work) {
    buzzer_beep(buzzer, current_duration_ms);
}

K_WORK_DEFINE(beep_work, beep_work_handler);

static void beep_timer_handler(struct k_timer *timer_id) {
    k_work_submit(&beep_work);
}

K_TIMER_DEFINE(beep_timer, beep_timer_handler, NULL);

int buzzer_start_periodic(uint32_t interval_sec, uint32_t duration_ms) {
    if (!device_is_ready(buzzer)) {
        return -ENODEV;
    }

    if (interval_sec == 0) {
        return -EINVAL;
    }

    /* Already running with the same configuration. Do not start timer from beginning */
    if (periodic_running && current_interval_sec == interval_sec
        && current_duration_ms == duration_ms) {
        return 0;
    }

    current_interval_sec = interval_sec;
    current_duration_ms = duration_ms;
    periodic_running = true;

    /* Start immediately (K_NO_WAIT) and repeat every interval_sec */
    k_timer_start(&beep_timer, K_NO_WAIT, K_SECONDS(interval_sec));
    return 0;
}

void buzzer_stop_periodic(void) {
    periodic_running = false;
    k_timer_stop(&beep_timer);
    k_work_cancel(&beep_work);

    if (device_is_ready(buzzer)) {
        buzzer_stop(buzzer);
    }
}

int buzzer_play_startup(void) {
    if (!device_is_ready(buzzer)) {
        return -ENODEV;
    }

    buzzer_beep(buzzer, 60);
    k_msleep(110);
    buzzer_beep(buzzer, 60);
    k_msleep(110);
    buzzer_beep(buzzer, 150);
    k_msleep(110);
    buzzer_beep(buzzer, 60);
    k_msleep(110);
    buzzer_beep(buzzer, 60);
    k_msleep(110);
    buzzer_beep(buzzer, 60);

    return 0;
}