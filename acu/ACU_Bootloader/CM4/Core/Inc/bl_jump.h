/*
 * bl_jump.h
 *
 *  Created on: Nov 29, 2026
 *      Author: georgegb
 */

#ifndef INC_BL_JUMP_H_
#define INC_BL_JUMP_H_


#include <stdint.h>
#include "main.h"

/*
 * magic field is valid if magic = "yjs4" or magic = "yjs7".
 * The '4' indicates this image_header is for the m4 core.
 * The '7' indicates this image_header is for the m7 core.
 */
typedef struct __attribute__((packed)) {
		uint16_t meta_version;
		uint16_t ipc_major;
		uint16_t ipc_minor;
		uint32_t image_size_bytes;
		uint32_t image_crc;
		uint8_t  git_hash[20];
		uint32_t magic;
} image_header_t;

/**
 * Assigns a name to the addresses defined in mem.ld.
 */
extern const uint8_t __m4_img_start[];
extern const uint8_t __m4_img_end[];
extern const uint8_t __m4_ram_start[];
extern const uint8_t __m4_ram_end[];

extern const uint8_t __m7_img_start[];
extern const uint8_t __m7_img_end[];
extern const uint8_t __m7_ram_start[];
extern const uint8_t __m7_ram_end[];

typedef enum {
	APP_VALIDATION_OK,
	INVALID_CORE_ARG,
	INVALID_APP_MAGIC,
	IMG_SIZE_OUT_OF_RANGE,
	CRC_MISMATCH,
	MSP_OUT_OF_RANGE,
	MSP_NOT_ALIGNED,
	RESET_HANDLER_NOT_THUMB,
	RESET_HANDLER_OUT_OF_RANGE,
	INVALID_REGION_ARG
} app_validation_err_code_t;

typedef struct {
	app_validation_err_code_t err;
	uint32_t bad_val;
} app_validation_result_t;

/**
 * Checks the image in [img_start, img_end) against its header before it is started.
 * ram_start/ram_end bound the initial stack pointer. core is 4 or 7 and must
 * match the last character of the header's magic.
 */
app_validation_result_t validate_app(
	const uint8_t *img_start,
	const uint8_t *img_end,
	const uint8_t *ram_start,
	const uint8_t *ram_end,
	volatile const image_header_t *image_header,
	const uint8_t core
);

typedef enum {
	USER_APP_START_OK,
	M7_BOOTS_AT_RESET,        /* option byte BCM7 = 1: M7 already running, set it to 0 */
	M7_ALREADY_RELEASED,      /* start_user_application() already called since reset */
	M7_BOOT_ADDR_NOT_ALIGNED, /* image start is not on a 64 KB boundary */
	M7_BOOT_ADDR_MISMATCH     /* BOOT_CM7_ADD0 option byte does not point at the image */
} user_app_start_err_code_t;

typedef struct {
	user_app_start_err_code_t err;
	uint32_t bad_val;
} user_app_start_result_t;

user_app_start_result_t start_user_application(const uint8_t *img_start);

void jump_to_network_app(void);

#endif /* INC_BL_JUMP_H_ */
