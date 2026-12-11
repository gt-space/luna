#ifndef CSV_REPLAY_H
#define CSV_REPLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "ff.h"

/* Set to 1 for SD-card CSV replay. Replay file: REPLAY.CSV. */
#define CSV_REPLAY_ENABLE 0
#define CSV_REPLAY_MAX_SAMPLES 2048U

typedef struct {
  float accel[3];
  float gyro[3];
  float mag[3];
  float pressure;
  float gps[3];
  uint32_t time_ms;
  bool mag_valid;
  bool baro_valid;
  bool gps_valid;
} csv_replay_sample_t;

FRESULT csv_replay_load(const char *path);
bool csv_replay_next(csv_replay_sample_t *sample);
uint32_t csv_replay_count(void);

#endif
