/*
 * bl_update.h
 *
 *  Created on: Nov 29, 2026
 *      Author: georgegb
 */

#ifndef INC_BL_UPDATE_H_
#define INC_BL_UPDATE_H_

#include "bl_jump.h"
#include "lwip/apps/tftp_client.h"

typedef enum {
    IMAGE_HEADER_RX_ERR_NONE = 0,
	IMAGE_HEADER_RX_ERR_CHAINED, /* should fit in one pbuf */
	IMAGE_HEADER_RX_ERR_TOO_BIG, /* pbuf payload too big */
	IMAGE_HEADER_RX_ERR_TOO_SMALL, /* pbuf payload too small */
	IMAGE_HEADER_RX_ERR_PEER, /* Received a TFTP ERROR (code in peer_code) */
	IMAGE_HEADER_RX_ERR_INCOMPLETE /* close called before the final short block */
} image_header_rx_err_t;

typedef struct {
    uint8_t buf[sizeof(image_header_t)];
    uint8_t transfer_complete;
    image_header_rx_err_t error; // custom error
    uint16_t peer_code; // TFTP error
    uint8_t finished;        /* set by close: the transfer is over        */
    uint8_t ok;              /* set by close: complete && no error        */
} image_header_rx_t;

err_t start_image_header_update();
err_t update_image_header();

typedef struct {
    uint32_t rx_bytes;
} elf_data_t;

#endif /* INC_BL_UPDATE_H_ */
