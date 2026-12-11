#include "csv_replay.h"

#include <stdlib.h>
#include <string.h>

#define CSV_REPLAY_LINE_SIZE 768U
#define CSV_REPLAY_MAX_COLUMNS 80U
#define COL_MISSING (-1)

typedef struct {
  int accel[3], gyro[3], mag[3], gps[3];
  int pressure, time_ms, baro_valid, mag_valid, gps_valid;
} csv_columns_t;

static csv_replay_sample_t samples[CSV_REPLAY_MAX_SAMPLES];
static uint32_t sample_count;
static uint32_t sample_index;

static void columns_init(csv_columns_t *c)
{
  memset(c, 0xFF, sizeof(*c));
}

static int column_index(const csv_columns_t *c, const char *name)
{
#define MATCH(field, label) if (strcmp(name, label) == 0) return c->field
  MATCH(accel[0], "accel0"); MATCH(accel[1], "accel1"); MATCH(accel[2], "accel2");
  MATCH(gyro[0], "gyro0"); MATCH(gyro[1], "gyro1"); MATCH(gyro[2], "gyro2");
  MATCH(mag[0], "mag0"); MATCH(mag[1], "mag1"); MATCH(mag[2], "mag2");
  MATCH(gps[0], "gps_lon"); MATCH(gps[1], "gps_lat"); MATCH(gps[2], "gps_alt");
  MATCH(pressure, "pressure"); MATCH(time_ms, "time_ms");
  MATCH(baro_valid, "baroV"); MATCH(mag_valid, "magV"); MATCH(gps_valid, "gpsV");
#undef MATCH
  return COL_MISSING;
}

static bool read_float(char **fields, uint32_t count, int index, float *out)
{
  char *end;
  if (index < 0 || (uint32_t)index >= count || fields[index] == NULL || fields[index][0] == '\0')
    return false;
  *out = strtof(fields[index], &end);
  return end != fields[index] && (*end == '\0' || *end == '\r' || *end == '\n');
}

static bool read_vector(char **fields, uint32_t count, const int indexes[3], float out[3])
{
  return read_float(fields, count, indexes[0], &out[0]) &&
         read_float(fields, count, indexes[1], &out[1]) &&
         read_float(fields, count, indexes[2], &out[2]);
}

FRESULT csv_replay_load(const char *path)
{
  FIL file;
  char line[CSV_REPLAY_LINE_SIZE];
  csv_columns_t columns;
  FRESULT result = f_open(&file, path, FA_READ);
  sample_count = sample_index = 0U;
  if (result != FR_OK) return result;

  if (f_gets(line, sizeof(line), &file) == NULL) {
    f_close(&file);
    return FR_INVALID_OBJECT;
  }

  columns_init(&columns);
  char *save;
  char *field = strtok_r(line, ",\r\n", &save);
  uint32_t col = 0U;
  while (field != NULL && col < CSV_REPLAY_MAX_COLUMNS) {
    int index = column_index(&columns, field);
    if (index != COL_MISSING) {
      /* Store recognized column positions by named header. */
      if (strcmp(field, "accel0") == 0) columns.accel[0] = (int)col;
      else if (strcmp(field, "accel1") == 0) columns.accel[1] = (int)col;
      else if (strcmp(field, "accel2") == 0) columns.accel[2] = (int)col;
      else if (strcmp(field, "gyro0") == 0) columns.gyro[0] = (int)col;
      else if (strcmp(field, "gyro1") == 0) columns.gyro[1] = (int)col;
      else if (strcmp(field, "gyro2") == 0) columns.gyro[2] = (int)col;
      else if (strcmp(field, "mag0") == 0) columns.mag[0] = (int)col;
      else if (strcmp(field, "mag1") == 0) columns.mag[1] = (int)col;
      else if (strcmp(field, "mag2") == 0) columns.mag[2] = (int)col;
      else if (strcmp(field, "gps_lon") == 0) columns.gps[0] = (int)col;
      else if (strcmp(field, "gps_lat") == 0) columns.gps[1] = (int)col;
      else if (strcmp(field, "gps_alt") == 0) columns.gps[2] = (int)col;
      else if (strcmp(field, "pressure") == 0) columns.pressure = (int)col;
      else if (strcmp(field, "time_ms") == 0) columns.time_ms = (int)col;
      else if (strcmp(field, "baroV") == 0) columns.baro_valid = (int)col;
      else if (strcmp(field, "magV") == 0) columns.mag_valid = (int)col;
      else if (strcmp(field, "gpsV") == 0) columns.gps_valid = (int)col;
    }
    col++;
    field = strtok_r(NULL, ",\r\n", &save);
  }

  if (columns.accel[0] < 0 || columns.gyro[0] < 0 || columns.pressure < 0 ||
      columns.time_ms < 0) {
    f_close(&file);
    return FR_INVALID_PARAMETER;
  }

  while (sample_count < CSV_REPLAY_MAX_SAMPLES && f_gets(line, sizeof(line), &file) != NULL) {
    char *fields[CSV_REPLAY_MAX_COLUMNS] = {0};
    uint32_t n = 0U;
    field = strtok_r(line, ",\r\n", &save);
    while (field != NULL && n < CSV_REPLAY_MAX_COLUMNS) {
      fields[n++] = field;
      field = strtok_r(NULL, ",\r\n", &save);
    }

    csv_replay_sample_t s = {0};
    float time_value;
    if (!read_vector(fields, n, columns.accel, s.accel) ||
        !read_vector(fields, n, columns.gyro, s.gyro) ||
        !read_float(fields, n, columns.pressure, &s.pressure)) {
      result = FR_INVALID_PARAMETER;
      break;
    }
    if (!read_float(fields, n, columns.time_ms, &time_value)) { result = FR_INVALID_PARAMETER; break; }
    s.time_ms = (uint32_t)time_value;
    s.mag_valid = read_vector(fields, n, columns.mag, s.mag);
    s.gps_valid = read_vector(fields, n, columns.gps, s.gps);
    float valid;
    if (columns.mag_valid >= 0 && read_float(fields, n, columns.mag_valid, &valid)) s.mag_valid = s.mag_valid && (valid != 0.0f);
    if (columns.gps_valid >= 0 && read_float(fields, n, columns.gps_valid, &valid)) s.gps_valid = s.gps_valid && (valid != 0.0f);
    s.baro_valid = true;
    if (columns.baro_valid >= 0 && read_float(fields, n, columns.baro_valid, &valid)) s.baro_valid = valid != 0.0f;
    samples[sample_count++] = s;
  }

  FRESULT close_result = f_close(&file);
  if (result == FR_OK) result = close_result;
  if (sample_count == 0U && result == FR_OK) result = FR_INVALID_PARAMETER;
  return result;
}

bool csv_replay_next(csv_replay_sample_t *sample)
{
  if (sample_count == 0U || sample == NULL) return false;
  if (sample_index >= sample_count) sample_index = 0U;
  *sample = samples[sample_index++];
  return true;
}

uint32_t csv_replay_count(void) { return sample_count; }
