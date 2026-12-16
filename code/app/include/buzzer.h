#ifndef VIIKATE_BUZZER_H
#define VIIKATE_BUZZER_H

#include <stdint.h>

int buzzer_start_periodic(uint32_t interval_sec, uint32_t duration_ms);
void buzzer_stop_periodic(void);
int buzzer_play_startup(void);

#endif