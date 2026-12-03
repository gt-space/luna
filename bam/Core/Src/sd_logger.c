/** @file sd_logger.c
 * @brief Buffered FatFs logging for BAM's completed sensor and EKF records.
 */
#include "sd_logger.h"
#include "sddebug.h"

#include <stdio.h>
#include <string.h>

#ifdef PERF_ANALYSIS
#include "main.h"
#endif

static const char bamFlightHeader[] =
    "time,q0,q1,q2,q3,long,lat,alt,vn,ve,vd,"
    "gb0,gb1,gb2,ab0,ab1,ab2,gsf0,gsf1,gsf2,"
    "asf0,asf1,asf2,accel0,accel1,accel2,"
    "gyro0,gyro1,gyro2,mag0,mag1,mag2,"
    "temp,pressure,stage1,stage2,fade_baro,fade_gps,"
    "blewUp,gpsData0,gpsData1,gpsData2,"
    "baroV,magV,gpsV,launched\r\n";

FRESULT write_state_vector_header(FIL *file)
{
  if (file == NULL) {
    return FR_INVALID_PARAMETER;
  }

  UINT written = 0U;
  FRESULT result = f_write(file, bamFlightHeader,
                           (UINT)(sizeof bamFlightHeader - 1U), &written);
  if (result != FR_OK) {
    return result;
  }
  if (written != sizeof bamFlightHeader - 1U) {
    return FR_DENIED;
  }
  return f_sync(file);
}

FRESULT write_state_vector(FIL *file,
                           const reco_message_t *record,
                           uint32_t timestamp,
                           bool launched,
                           bool baro_valid,
                           bool mag_valid,
                           bool gps_valid)
{
  if (file == NULL || record == NULL) {
    return FR_INVALID_PARAMETER;
  }

  static char row[768];
#ifdef PERF_ANALYSIS
  static uint32_t format_count;
  static uint64_t format_total_cycles;
  uint32_t format_start_cycles = DWT->CYCCNT;
#endif
  int length = snprintf(row, sizeof row,
      "%lu,%.9g,%.9g,%.9g,%.9g,"
      "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
      "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
      "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
      "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
      "%.9g,%.9g,%.9g,%.9g,%.9g,"
      "%u,%u,%.9g,%.9g,%u,"
      "%.9g,%.9g,%.9g,%u,%u,%u,%u\r\n",
      (unsigned long)timestamp,
      record->quaternion[0], record->quaternion[1],
      record->quaternion[2], record->quaternion[3],
      record->llaPos[0], record->llaPos[1], record->llaPos[2],
      record->velocity[0], record->velocity[1], record->velocity[2],
      record->gBias[0], record->gBias[1], record->gBias[2],
      record->aBias[0], record->aBias[1], record->aBias[2],
      record->gSF[0], record->gSF[1], record->gSF[2],
      record->aSF[0], record->aSF[1], record->aSF[2],
      record->linAccel[0], record->linAccel[1], record->linAccel[2],
      record->angularRate[0], record->angularRate[1], record->angularRate[2],
      record->magData[0], record->magData[1], record->magData[2],
      record->temperature, record->pressure,
      (unsigned)record->stage1En, (unsigned)record->stage2En,
      record->fading_memory_baro, record->fading_memory_gps,
      (unsigned)record->blewUp,
      record->gpsData[0], record->gpsData[1], record->gpsData[2],
      (unsigned)baro_valid, (unsigned)mag_valid, (unsigned)gps_valid,
      (unsigned)launched);

#ifdef PERF_ANALYSIS
  format_total_cycles += (uint32_t)(DWT->CYCCNT - format_start_cycles);
  format_count++;
  if (format_count == 1000U) {
    float average_cycles = (float)format_total_cycles / 1000.0f;
    float average_ms = (average_cycles * 1000.0f) / (float)SystemCoreClock;
    printf("snprintf average over 1000 calls: %.2f cycles, %.4f ms\r\n",
           average_cycles, average_ms);
    format_count = 0U;
    format_total_cycles = 0U;
  }
#endif

  if (length < 0 || (size_t)length >= sizeof row) {
    return FR_INVALID_PARAMETER;
  }

  UINT written = 0U;
  FRESULT result = f_write(file, row, (UINT)length, &written);
  if (result != FR_OK) {
    return result;
  }
  return (written == (UINT)length) ? FR_OK : FR_DENIED;
}


#define SD_LOG_QUEUE_CAPACITY 64U

static reco_message_t log_queue[SD_LOG_QUEUE_CAPACITY];
static uint32_t log_head;
static uint32_t log_tail;
static uint32_t log_count;
static volatile uint32_t log_dropped;

///**
// * @brief Copy a record into the RAM queue or count it as dropped.
// * @param record Record to copy.
// */
//static void enqueue_sd_log_record(const reco_message_t *record)
//{
//  if (log_count == SD_LOG_QUEUE_CAPACITY) {
//    ++log_dropped;
//    return;
//  }
//
//  log_queue[log_head] = *record;
//  log_head = (log_head + 1U) % SD_LOG_QUEUE_CAPACITY;
//  ++log_count;
//}
//
///**
// * @brief Capture a timestamp and copy the logged fields from the RECO buffer.
// * @param record Destination record.
// * @param completed Completed sensor and EKF data.
// */
//static void fill_sd_log_record(const reco_message_t *completed, uint32_t timestamp_ms)
//{
//  record->timestamp_ms = timestamp_ms;
//  memcpy(&record->state, completed, sizeof(reco_message_t));
//}
//
//#define SD_LOG_BATCH_RECORDS 16U
//_Static_assert(SD_LOG_QUEUE_CAPACITY % SD_LOG_BATCH_RECORDS == 0U,
//               "Log batches must fit evenly in the queue");
//
//static volatile FRESULT log_result = FR_NOT_READY;
//static bool log_open;
//static volatile bool log_stop_requested;
//static uint32_t batches_since_sync;
//
///**
// * @brief Register the disk driver, mount FAT32, and create the log file.
// * @return FatFs status. An existing log is preserved.
// */
//static FRESULT open_sd_log(void)
//{
//  MX_FATFS_Init();
//
//  if (retUSER != 0U) {
//    return FR_NOT_ENABLED;
//  }
//
//  FRESULT result = f_mount(&USERFatFS, USERPath, 1);
//  if (result != FR_OK) {
//    return result;
//  }
//
//  if (USERFatFS.fs_type != FS_FAT32) {
//    return FR_NO_FILESYSTEM;
//  }
//
//  return f_open(&USERFile, "0:/BAMLOG.BIN", FA_WRITE | FA_CREATE_NEW);
//}
//
///**
// * @brief Write a queued batch and advance the queue after a complete write.
// * @param flush Allow a partial batch while stopping.
// * @return FatFs status, or FR_DENIED for a short write.
// */
//static FRESULT write_sd_log_batch(bool flush)
//{
//  if (log_count == 0U || (!flush && log_count < SD_LOG_BATCH_RECORDS))
//  {
//    return FR_OK;
//  }
//
//  /* The tail advances in full batches until the final write. */
//  const uint32_t records = log_count < SD_LOG_BATCH_RECORDS
//      ? log_count : SD_LOG_BATCH_RECORDS;
//  const UINT bytes = records * sizeof log_queue[0];
//  UINT written = 0U;
//
//  FRESULT result = f_write(&USERFile, &log_queue[log_tail], bytes, &written);
//
//  if (result != FR_OK)
//  {
//    return result;
//  }
//
//  if (written != bytes)
//  {
//    return FR_DENIED;
//  }
//
//  log_tail = (log_tail + records) % SD_LOG_QUEUE_CAPACITY;
//  log_count -= records;
//
//  if (!flush && ++batches_since_sync == 8U)
//  {
//    batches_since_sync = 0U;
//    return f_sync(&USERFile);
//  }
//
//  return FR_OK;
//}
//
///** @brief Drain pending records, close the file, and preserve the first error. */
//static void stop_sd_log(void)
//{
//  if (!log_open)
//  {
//    return;
//  }
//
//  while (log_count > 0U && log_result == FR_OK)
//  {
//    log_result = write_sd_log_batch(true);
//  }
//
//  FRESULT result = f_close(&USERFile);
//  if (log_result == FR_OK)
//  {
//    log_result = result;
//  }
//  log_open = false;
//}
//
//void SD_Logger_Init(void)
//{
//  log_result = open_sd_log();
//  log_open = (log_result == FR_OK);
//}
//
//void SD_Logger_PollStop(void)
//{
//  if (log_stop_requested)
//  {
//    log_stop_requested = false;
//    stop_sd_log();
//  }
//}
//
//void SD_Logger_Record(const reco_message_t *completed)
//{
//  if (log_open && log_result == FR_OK)
//  {
//    sd_log_record_t record;
//    fill_sd_log_record(&record, completed);
//    enqueue_sd_log_record(&record);
//    log_result = write_sd_log_batch(false);
//  }
//}
