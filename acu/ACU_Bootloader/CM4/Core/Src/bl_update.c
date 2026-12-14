/*
 * bl_update.c
 *
 *  Created on: Nov 29, 2026
 *      Author: georgegb
 */

#include "bl_update.h"
#include <string.h>

/* Should never be used */
static void* image_header_open(const char *fname, const char *mode, u8_t is_write) { return NULL; }

static void image_header_close(void *handle) {
	image_header_rx_t *image_header_handle = (image_header_rx_t *) handle;
	// Only flag an incomplete transfer if nothing more specific is already recorded
	if (!image_header_handle->transfer_complete && image_header_handle->error == IMAGE_HEADER_RX_ERR_NONE) {
		image_header_handle->error = IMAGE_HEADER_RX_ERR_INCOMPLETE;
	}
	image_header_handle->ok = image_header_handle->transfer_complete && image_header_handle->error == IMAGE_HEADER_RX_ERR_NONE;
	image_header_handle->finished = 1;
}

/* Should never be used */
static int image_header_read(void *handle, void *buf, int bytes) { return -1; };

static int image_header_write(void *handle, struct pbuf *p) {
	image_header_rx_t *image_header_handle = (image_header_rx_t *) handle;
	if (image_header_handle->error) return -1;
	if (p->next != NULL) {
		// Assuming that everything will fit into one pbuf. This simplifies code
		image_header_handle->error = IMAGE_HEADER_RX_ERR_CHAINED;
		return -1;
	}
	if (p->len > sizeof(image_header_t)) {
		image_header_handle->error = IMAGE_HEADER_RX_ERR_TOO_BIG;
		return -1;
	} else if (p->len < sizeof(image_header_t)) {
		image_header_handle->error = IMAGE_HEADER_RX_ERR_TOO_SMALL;
		return -1;
	}

	memcpy(image_header_handle->buf, p->payload, sizeof(image_header_t));
	image_header_handle->transfer_complete = 1;
	return 0;
}

static void image_header_error(void *handle, int err, const char *msg, int size) {
    image_header_rx_t *image_header_handle = (image_header_rx_t *) handle;
    image_header_handle->error = IMAGE_HEADER_RX_ERR_PEER;
    image_header_handle->peer_code = lwip_ntohs((uint16_t) err);
}

static struct tftp_context image_header_rx_ctx = {
	.open = image_header_open,
	.close = image_header_close,
	.read = image_header_read,
	.write = image_header_write,
	.error = image_header_error
};

static image_header_rx_t image_header_rx;

err_t start_image_header_update() {
	memset(&image_header_rx, 0, sizeof(image_header_rx_t));
	return tftp_init_client(&image_header_rx_ctx);
}

err_t update_image_header(const ip_addr_t *ip_addr) {
	return tftp_get((void *) &image_header_rx, ip_addr, 69, "new_image.hash", TFTP_MODE_OCTET);
}

static void* elf_open(const char *fname, const char *mode, u8_t is_write) { return NULL; }
static void elf_close(void *handle);
static int elf_read(void *handle, void *buf, int bytes) { return -1; }
static int elf_write(void *handle, struct pbuf *p);
static void elf_error(void *handle, int err, const char *msg, int size);

static struct tftp_context elf_ctx = {
	.open = elf_open,
	.close = elf_close,
	.read = elf_read,
	.write = elf_write,
	.error = elf_error
};
