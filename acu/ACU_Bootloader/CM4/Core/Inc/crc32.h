/*
 * crc32.h
 *
 *  Created on: Dec 14, 2026
 *      Author: georgegb
 */

#ifndef INC_CRC32_H_
#define INC_CRC32_H_

#include <stdint.h>

uint32_t crc32(const uint8_t *data, uint32_t num_bytes);

#endif /* INC_CRC32_H_ */
