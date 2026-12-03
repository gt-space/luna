/******************************************************************************
 *  File        : sd_spi.h (SDSC/SDHC support)
 *  Author      : ControllersTech
 *  Website     : https://controllerstech.com
 *  Date        : June 26, 2025
 *
 *  Description :
 *    This file is part of a custom STM32/Embedded tutorial series.
 *    For documentation, updates, and more examples, visit the website above.
 *
 *  Note :
 *    This code is written and maintained by ControllersTech.
 *    You are free to use and modify it for learning and development.
 ******************************************************************************/

#ifndef __SD_SPI_H__
#define __SD_SPI_H__

#include "main.h"  // or your specific STM32 family header
#include <stdint.h>

#define CMD0  (0)
#define CMD8  (8)
#define CMD17 (17)
#define CMD24 (24)
#define CMD55 (55)
#define CMD58 (58)
#define ACMD41 (41)

typedef enum {
    SD_OK = 0,
    SD_ERROR,
    SD_BUSY   // non-blocking stream still working; poll again later
} SD_Status;

extern uint8_t card_initialized;

SD_Status SD_SPI_Init(void);
SD_Status SD_ReadBlocks(uint8_t *buff, uint32_t sector, uint32_t count);
SD_Status SD_WriteBlocks(const uint8_t *buff, uint32_t sector, uint32_t count);
SD_Status SD_ReadMultiBlocks(uint8_t *buff, uint32_t sector, uint32_t count);
SD_Status SD_WriteMultiBlocks(const uint8_t *buff, uint32_t sector, uint32_t count);
uint8_t sd_is_sdhc(void);

/* Erase sectors [first, last] (blocking, can take seconds: boot only). */
SD_Status SD_EraseSectors(uint32_t first, uint32_t last);

/*
 * Non-blocking multi-block write stream (CMD25). Once begun, the card is owned
 * by the stream: FatFS and the blocking functions above must not be used.
 * Only call Begin/Write/End after SD_StreamPoll() returned SD_OK.
 */
SD_Status SD_StreamBegin(uint32_t sector);       // blocking command, ~tens of us
SD_Status SD_StreamWrite(const uint8_t *block);  // copies 512 B, starts DMA, returns
void      SD_StreamEnd(void);                    // stop token; card goes busy
SD_Status SD_StreamPoll(void);                   // SD_OK ready, SD_BUSY, SD_ERROR

#endif // __SD_SPI_H__
