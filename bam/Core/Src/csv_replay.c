#include "csv_replay.h"

#ifdef CSV_REPLAY_ENABLE

#include <stdlib.h>
#include <string.h>

#define CSV_REPLAY_LINE_SIZE 768U
#define CSV_REPLAY_MAX_COLUMNS 80U
#define COL_MISSING (-1)

typedef struct {
  int accel[3], gyro[3], mag[3], gps[3];
  int pressure, time_ms, baro_valid, mag_valid, gps_valid;
} csv_columns_t;

static FIL replay_file;
static bool replay_file_open;
static csv_columns_t replay_columns;

static void columns_init(csv_columns_t *c)
{
  memset(c, 0xFF, sizeof(*c));
}

static int column_index(const char *name)
{
#define MATCH(label) if (strcmp(name, label) == 0) return 0
  MATCH("accel0"); MATCH("accel1"); MATCH("accel2");
  MATCH("gyro0"); MATCH("gyro1"); MATCH("gyro2");
  MATCH("mag0"); MATCH("mag1"); MATCH("mag2");
  MATCH("gps_lon"); MATCH("gps_lat"); MATCH("gps_alt");
  MATCH("pressure"); MATCH("time_ms");
  MATCH("baroV"); MATCH("magV"); MATCH("gpsV");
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
  char line[CSV_REPLAY_LINE_SIZE];
  FRESULT result;

  if (replay_file_open) {
    f_close(&replay_file);
    replay_file_open = false;
  }

  result = f_open(&replay_file, path, FA_READ);
  if (result != FR_OK) return result;
  replay_file_open = true;

  if (f_gets(line, sizeof(line), &replay_file) == NULL) {
    f_close(&replay_file);
    replay_file_open = false;
    return FR_INVALID_OBJECT;
  }

  columns_init(&replay_columns);
  char *save;
  char *field = strtok_r(line, ",\r\n", &save);
  uint32_t col = 0U;
  while (field != NULL && col < CSV_REPLAY_MAX_COLUMNS) {
    int index = column_index(field);
    if (index != COL_MISSING) {
      /* Store recognized column positions by named header. */
      if (strcmp(field, "accel0") == 0) replay_columns.accel[0] = (int)col;
      else if (strcmp(field, "accel1") == 0) replay_columns.accel[1] = (int)col;
      else if (strcmp(field, "accel2") == 0) replay_columns.accel[2] = (int)col;
      else if (strcmp(field, "gyro0") == 0) replay_columns.gyro[0] = (int)col;
      else if (strcmp(field, "gyro1") == 0) replay_columns.gyro[1] = (int)col;
      else if (strcmp(field, "gyro2") == 0) replay_columns.gyro[2] = (int)col;
      else if (strcmp(field, "mag0") == 0) replay_columns.mag[0] = (int)col;
      else if (strcmp(field, "mag1") == 0) replay_columns.mag[1] = (int)col;
      else if (strcmp(field, "mag2") == 0) replay_columns.mag[2] = (int)col;
      else if (strcmp(field, "gps_lon") == 0) replay_columns.gps[0] = (int)col;
      else if (strcmp(field, "gps_lat") == 0) replay_columns.gps[1] = (int)col;
      else if (strcmp(field, "gps_alt") == 0) replay_columns.gps[2] = (int)col;
      else if (strcmp(field, "pressure") == 0) replay_columns.pressure = (int)col;
      else if (strcmp(field, "time_ms") == 0) replay_columns.time_ms = (int)col;
      else if (strcmp(field, "baroV") == 0) replay_columns.baro_valid = (int)col;
      else if (strcmp(field, "magV") == 0) replay_columns.mag_valid = (int)col;
      else if (strcmp(field, "gpsV") == 0) replay_columns.gps_valid = (int)col;
    }
    col++;
    field = strtok_r(NULL, ",\r\n", &save);
  }

  if (replay_columns.accel[0] < 0 || replay_columns.accel[1] < 0 || replay_columns.accel[2] < 0 ||
      replay_columns.gyro[0] < 0 || replay_columns.gyro[1] < 0 || replay_columns.gyro[2] < 0 ||
      replay_columns.pressure < 0 || replay_columns.time_ms < 0) {
    f_close(&replay_file);
    replay_file_open = false;
    return FR_INVALID_PARAMETER;
  }

  return FR_OK;
}

FRESULT csv_replay_close(void)
{
  if (!replay_file_open) {
    return FR_OK;
  }

  FRESULT result = f_close(&replay_file);
  replay_file_open = false;
  return result;
}

bool csv_replay_next(csv_replay_sample_t *sample)
{
  char line[CSV_REPLAY_LINE_SIZE];
  char *fields[CSV_REPLAY_MAX_COLUMNS] = {0};
  uint32_t n = 0U;
  char *save;
  char *field;
  float time_value;
  float valid;

  if (!replay_file_open || sample == NULL) return false;
  if (f_gets(line, sizeof(line), &replay_file) == NULL) {
    (void)csv_replay_close();
    return false;
  }

  field = strtok_r(line, ",\r\n", &save);
  while (field != NULL && n < CSV_REPLAY_MAX_COLUMNS) {
    fields[n++] = field;
    field = strtok_r(NULL, ",\r\n", &save);
  }

  csv_replay_sample_t parsed = {0};
  if (!read_vector(fields, n, replay_columns.accel, parsed.accel) ||
      !read_vector(fields, n, replay_columns.gyro, parsed.gyro) ||
      !read_float(fields, n, replay_columns.pressure, &parsed.pressure) ||
      !read_float(fields, n, replay_columns.time_ms, &time_value)) {
    (void)csv_replay_close();
    return false;
  }

  parsed.time_ms = (uint32_t)time_value;
  parsed.mag_valid = read_vector(fields, n, replay_columns.mag, parsed.mag);
  parsed.gps_valid = read_vector(fields, n, replay_columns.gps, parsed.gps);
  if (replay_columns.mag_valid >= 0 && read_float(fields, n, replay_columns.mag_valid, &valid))
    parsed.mag_valid = parsed.mag_valid && (valid != 0.0f);
  if (replay_columns.gps_valid >= 0 && read_float(fields, n, replay_columns.gps_valid, &valid))
    parsed.gps_valid = parsed.gps_valid && (valid != 0.0f);
  parsed.baro_valid = true;
  if (replay_columns.baro_valid >= 0 && read_float(fields, n, replay_columns.baro_valid, &valid))
    parsed.baro_valid = valid != 0.0f;

  *sample = parsed;
  return true;
}

#endif /* CSV_REPLAY_ENABLE */
