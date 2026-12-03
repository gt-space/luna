/** @file sd_logger.h
 * @brief Non-blocking binary flight log.
 *
 * At boot, sd_log_open() creates a new BAMnnnnn.BIN, preallocates it, erases
 * its sectors, and hands the card to a CMD25 write stream. After that the main
 * loop only calls sd_log_record() (copy into a RAM ring, ~1 us) and
 * sd_log_poll() (advances the SD stream without ever waiting on the card).
 *
 * The file is a circular buffer of sd_log_record_t: when full it wraps and keeps
 * the newest ~25 min. Decode with tools/bamlog_to_csv.py, which keeps valid
 * records and sorts them by seq.
 *
 * FatFS must not be used after sd_log_open(): the stream owns the card.
 */
#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "comms.h"
#include "fatfs.h"

#define SD_LOG_MAGIC 0x314D4142U  // "BAM1" little-endian; bump on layout change

#define SD_LOG_FLAG_LAUNCHED   (1U << 0)
#define SD_LOG_FLAG_BARO_VALID (1U << 1)
#define SD_LOG_FLAG_MAG_VALID  (1U << 2)
#define SD_LOG_FLAG_GPS_VALID  (1U << 3)

typedef struct __attribute__((packed)) {
  uint32_t magic;    // SD_LOG_MAGIC; erased sectors read 0x00/0xFF
  uint32_t seq;      // increments every sample, including dropped ones
  uint32_t time_ms;  // get_system_time()
  uint32_t flags;    // SD_LOG_FLAG_*
  reco_message_t state;
} sd_log_record_t;

_Static_assert(sizeof(sd_log_record_t) == 220U,
               "Update tools/bamlog_to_csv.py and SD_LOG_MAGIC");

/** Samples lost because the ring was full (card stalled > ring capacity). */
extern volatile uint32_t sd_log_dropped;

/** Create, preallocate and erase the log file, then start streaming.
 *  Blocking (erase can take seconds). Call once after sd_mount(). */
FRESULT sd_log_open(void);

/** Queue one completed sample. Never touches the card. */
void sd_log_record(const reco_message_t *state, uint32_t time_ms, uint32_t flags);

/** Advance the SD write stream by at most one block. Never blocks on the card. */
void sd_log_poll(void);

/** True once logging has stopped because of a card error. */
bool sd_log_failed(void);

#endif
