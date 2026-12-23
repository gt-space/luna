/** @file sd_logger.c
 * @brief Non-blocking binary flight log. See sd_logger.h.
 */
#include "sd_logger.h"
#include "sd_spi.h"

#include <stdio.h>
#include <string.h>

/* Records must line up again after the file wraps:
 * lcm(232, 512) = 14848 B = 29 sectors, so the file is a multiple of 29. */
#define LOG_FILE_SECTORS (29U * 4520U)  // about 64 MiB, ~= 24.1 min at 200 Hz
_Static_assert((LOG_FILE_SECTORS * 512U) % sizeof(sd_log_record_t) == 0U,
               "Log file must hold a whole number of records");

/* Covers ~0.7 s of card stall at 46 KB/s; the SD spec worst case is 0.25-0.5 s. */
#define LOG_RING_BYTES (64U * 512U)
_Static_assert((LOG_RING_BYTES & (LOG_RING_BYTES - 1U)) == 0U,
               "Ring size must be a power of two so the counters can wrap");

#define LOG_MAX_FRAGS 32U

typedef struct {
  uint32_t first_sector;
  uint32_t sectors;
} log_frag_t;

static uint8_t ring[LOG_RING_BYTES] __attribute__((aligned(4)));
static uint32_t ring_head;  // bytes ever queued (wraps at 2^32, a multiple of the ring)
static uint32_t ring_tail;  // bytes ever handed to the card; multiple of 512
static uint32_t seq;
static FIL fatfs_log_file;
static bool fatfs_log_open;
static bool fatfs_log_failed;
static uint32_t fatfs_log_records_since_sync;

static log_frag_t frags[LOG_MAX_FRAGS];
static uint32_t frag_count;
static uint32_t frag_idx;   // fragment being streamed
static uint32_t frag_pos;   // sectors written into it

static enum { LOG_OFF, LOG_NEED_BEGIN, LOG_STREAMING, LOG_FAILED } log_state = LOG_OFF;

volatile uint32_t sd_log_dropped;

/** Map the preallocated file's cluster chain to physical sector runs. */
static FRESULT map_fragments(FIL *file)
{
  DWORD clmt[2U + 2U * LOG_MAX_FRAGS + 1U];
  clmt[0] = sizeof clmt / sizeof clmt[0];
  file->cltbl = clmt;
  FRESULT res = f_lseek(file, CREATE_LINKMAP);
  file->cltbl = NULL;
  if (res != FR_OK) {
    return res;  // FR_NOT_ENOUGH_CORE: card too fragmented, reformat it
  }

  const FATFS *vol = file->fs;
  uint32_t remaining = LOG_FILE_SECTORS;
  frag_count = 0U;
  for (const DWORD *p = &clmt[1]; *p != 0U && remaining > 0U; p += 2) {
    uint32_t sectors = p[0] * vol->csize;
    if (sectors > remaining) {
      sectors = remaining;  // clusters round the file up; use only what we asked for
    }
    frags[frag_count].first_sector = vol->database + (p[1] - 2U) * vol->csize;
    frags[frag_count].sectors = sectors;
    frag_count++;
    remaining -= sectors;
  }
  return remaining == 0U ? FR_OK : FR_INT_ERR;
}

FRESULT sd_log_open(void)
{
  // A new file per boot, so a reset (e.g. the goldfish timer) never
  // overwrites the previous flight.
  static FIL file;
  char name[16];
  FILINFO info;
  uint32_t n = 1U;
  for (; n < 100000U; n++) {
    snprintf(name, sizeof name, "0:/BAM%05lu.BIN", (unsigned long)n);
    if (f_stat(name, &info) == FR_NO_FILE) {
      break;
    }
  }

  FRESULT res = f_open(&file, name, FA_CREATE_NEW | FA_WRITE);
  if (res != FR_OK) {
    return res;
  }
  // Seeking past the end allocates clusters without writing them.
  res = f_lseek(&file, LOG_FILE_SECTORS * 512U);
  if (res == FR_OK && f_size(&file) != LOG_FILE_SECTORS * 512U) {
    res = FR_DENIED;  // card full
  }
  if (res == FR_OK) {
    res = f_sync(&file);  // directory entry now has the final size
  }
  if (res == FR_OK) {
    res = map_fragments(&file);
  }
  FRESULT close_res = f_close(&file);
  if (res != FR_OK) {
    return res;
  }
  if (close_res != FR_OK) {
    return close_res;
  }

  // Erase so stale records from old files in these clusters can't be decoded
  // as ours. Erased sectors read 0x00 or 0xFF, never SD_LOG_MAGIC.
  for (uint32_t i = 0U; i < frag_count; i++) {
    const log_frag_t *f = &frags[i];
    if (SD_EraseSectors(f->first_sector, f->first_sector + f->sectors - 1U) != SD_OK) {
      return FR_DISK_ERR;
    }
  }

  frag_idx = 0U;
  frag_pos = 0U;
  log_state = LOG_NEED_BEGIN;
  return FR_OK;
}

FRESULT sd_log_fatfs_open(void)
{
  char name[16];
  FILINFO info;
  uint32_t n;
  FRESULT res;

  if (fatfs_log_open) {
    return FR_INVALID_OBJECT;
  }

  for (n = 1U; n < 100000U; n++) {
    snprintf(name, sizeof name, "0:/BAM%05lu.BIN", (unsigned long)n);
    res = f_stat(name, &info);
    if (res == FR_NO_FILE) {
      break;
    }
    if (res != FR_OK) {
      return res;
    }
  }
  if (n == 100000U) {
    return FR_TOO_MANY_OPEN_FILES;
  }

  res = f_open(&fatfs_log_file, name, FA_CREATE_NEW | FA_WRITE);
  if (res != FR_OK) {
    return res;
  }

  seq = 0U;
  fatfs_log_records_since_sync = 0U;
  fatfs_log_failed = false;
  fatfs_log_open = true;
  return FR_OK;
}

FRESULT sd_log_fatfs_record(const reco_message_t *state, const sd_log_imu2_t *imu2,
                            uint32_t time_ms, uint32_t flags)
{
  sd_log_record_t rec;
  UINT bytes_written = 0U;
  FRESULT res;

  if (!fatfs_log_open || state == NULL || imu2 == NULL) {
    return FR_INVALID_OBJECT;
  }
  if (fatfs_log_failed) {
    return FR_DISK_ERR;
  }

  rec.magic = SD_LOG_MAGIC;
  rec.seq = seq++;
  rec.time_ms = time_ms;
  rec.flags = flags;
  rec.state = *state;
  rec.imu2 = *imu2;

  res = f_write(&fatfs_log_file, &rec, sizeof rec, &bytes_written);
  if (res != FR_OK || bytes_written != sizeof rec) {
    fatfs_log_failed = true;
    return res != FR_OK ? res : FR_DISK_ERR;
  }

  if (++fatfs_log_records_since_sync >= 32U) {
    res = f_sync(&fatfs_log_file);
    if (res != FR_OK) {
      fatfs_log_failed = true;
      return res;
    }
    fatfs_log_records_since_sync = 0U;
  }
  return FR_OK;
}

FRESULT sd_log_fatfs_close(void)
{
  FRESULT res;

  if (!fatfs_log_open) {
    return FR_OK;
  }

  res = f_close(&fatfs_log_file);
  fatfs_log_open = false;
  return res;
}

void sd_log_record(const reco_message_t *state, const sd_log_imu2_t *imu2,
                   uint32_t time_ms, uint32_t flags)
{
  if (log_state == LOG_OFF || log_state == LOG_FAILED) {
    return;
  }

  sd_log_record_t rec = {
    .magic = SD_LOG_MAGIC,
    .seq = seq++,
    .time_ms = time_ms,
    .flags = flags,
    .state = *state,
    .imu2 = *imu2,
  };

  if (LOG_RING_BYTES - (ring_head - ring_tail) < sizeof rec) {
    sd_log_dropped++;  // seq still advanced, so the gap shows up in the decoded log
    return;
  }

  uint32_t at = ring_head % LOG_RING_BYTES;
  uint32_t first = LOG_RING_BYTES - at;
  if (first >= sizeof rec) {
    memcpy(&ring[at], &rec, sizeof rec);
  } else {
    memcpy(&ring[at], &rec, first);
    memcpy(ring, (const uint8_t *)&rec + first, sizeof rec - first);
  }
  ring_head += sizeof rec;
}

void sd_log_poll(void)
{
  if (log_state == LOG_OFF || log_state == LOG_FAILED) {
    return;
  }

  SD_Status s = SD_StreamPoll();
  if (s == SD_BUSY) {
    return;
  }
  if (s != SD_OK) {
    log_state = LOG_FAILED;
    return;
  }

  // Card is idle: start at most one new operation, then return.
  if (ring_head - ring_tail < 512U) {
    return;  // not a full sector queued yet
  }

  if (log_state == LOG_NEED_BEGIN) {
    if (SD_StreamBegin(frags[frag_idx].first_sector) != SD_OK) {
      log_state = LOG_FAILED;
      return;
    }
    log_state = LOG_STREAMING;
  }

  if (frag_pos == frags[frag_idx].sectors) {
    // End of this run of sectors: stop, then begin at the next one
    // (or wrap to the start of the file).
    SD_StreamEnd();
    frag_idx = (frag_idx + 1U) % frag_count;
    frag_pos = 0U;
    log_state = LOG_NEED_BEGIN;
    return;
  }

  // Sectors are 512-aligned in the ring, so each one is contiguous.
  // SD_StreamWrite copies it, so the slot can be reused immediately.
  if (SD_StreamWrite(&ring[ring_tail % LOG_RING_BYTES]) != SD_OK) {
    log_state = LOG_FAILED;
    return;
  }
  ring_tail += 512U;
  frag_pos++;
}

bool sd_log_failed(void)
{
  return log_state == LOG_FAILED;
}
