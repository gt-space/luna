/*
 * crc32.c
 *
 *  Created on: Dec 14, 2026
 *      Author: georgegb
 */

#include "crc32.h"

uint32_t crc32(const uint8_t *data, uint32_t num_bytes) {
    uint32_t crc = 0xFFFFFFFFU;

    for (uint32_t i = 0; i < num_bytes; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
        	crc = (crc >> 1) ^ (0xEDB88320U & -(crc & 1U));
        }
    }

    return ~crc;
}
