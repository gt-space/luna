#include "bl_jump.h"
#include "crc32.h"

static void reset_mpu(void) {
	HAL_MPU_Disable();

	uint32_t regions = (MPU->TYPE & MPU_TYPE_DREGION_Msk) >> MPU_TYPE_DREGION_Pos;

	// Select each region number, clear permissions, clear base address
	for (uint32_t i = 0; i < regions; i++) {
		MPU->RNR = i;
		MPU->RASR = 0;
		MPU->RBAR = 0;
	}

	/**
	 * Section 2.24 of STM32 Cortex-M4 MCUs and MPUs programming manual
	 * States that a modification to MPU should be followed by DSB and ISB to ensure
	 * that subsequent operations conform to the intended MPU configuration.
	 *
	 * Page 46 of ARM Cortex-M Programming Guide to Memory Barrier Instructions Application Note 321
	 * states that ISB should be added if MPU changes affect program memory.
	 */
	__DSB();
	__ISB();
}

static void __attribute__((noreturn)) start_network_app(uint32_t sp, uint32_t pc)
{
    __asm volatile (
        "msr msp, %0 \n"
        "bx  %1      \n"
        :
        : "r"(sp), "r"(pc)
        : "memory"
    );
    __builtin_unreachable();
}

void jump_to_network_app(void) {
	__disable_irq(); // PRIMASK. Prevents any interrupt from being handled by CPU

    /* Hard reset of the whole Ethernet peripheral (RM0399 9.7.28, RCC_AHB1RSTR
     * bit 15 ETH1MACRST): every Ethernet register, DMA included, returns to its
     * power-on value. No graceful stop (RM0399 61.9.5) first: any frame in
     * flight is discarded on purpose, and the network app re-initializes
     * Ethernet from scratch. Only this bit is touched; never reset the whole
     * AHB1 bus here (bit 14 ARTRST must not be set while running from flash).
     */
    __HAL_RCC_ETH1MAC_FORCE_RESET();
    __HAL_RCC_ETH1MAC_RELEASE_RESET();

    // Hard reset of the I2C1 peripheral
	__HAL_RCC_I2C1_FORCE_RESET();
	__HAL_RCC_I2C1_RELEASE_RESET();

    /* Device memory: accesses to the same peripheral arrive in program order,
     * and a read must be answered by the RCC itself. So once this read returns,
     * the RELEASE write has reached the RCC. The DSB makes the core wait for
     * the read before continuing (AN321 4.9 steps 1-2).
    */
    (void)RCC->AHB1RSTR;
    __DSB();

	volatile uint32_t *vector_table = (volatile uint32_t *) __m4_img_start;
	uint32_t network_app_msp = vector_table[0];
	uint32_t network_app_rst_handler = vector_table[1];

	for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++) {
	    NVIC->ICER[i] = 0xFFFFFFFF; /* disable every interrupt in this group of 32 */
	    NVIC->ICPR[i] = 0xFFFFFFFF; /* clear every pending one in this group of 32 */
	}

	/* AN321 4.9 step 5: the IRQ synchronizer may re-pend the Ethernet IRQs for a
	 * few cycles after the reset. Ethernet is in reset so it can't keep asserting:
	 * this loop runs at most once or twice. Currently the ETH interrupts are not
	 * enabled so this only serves a purpose if they do get enabled. */
	while (NVIC_GetPendingIRQ(ETH_IRQn) || NVIC_GetPendingIRQ(ETH_WKUP_IRQn)) {
	    NVIC_ClearPendingIRQ(ETH_IRQn);
	    NVIC_ClearPendingIRQ(ETH_WKUP_IRQn);
	}

	// Stop SysTick and clear a pending SysTick interrupt. SysTick is a system exception and not controlled by NVIC
	SysTick->CTRL = 0;
	SysTick->LOAD = 0;
	SysTick->VAL  = 0;
	SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;

	reset_mpu();

	start_network_app(network_app_msp, network_app_rst_handler);
}

/**
 * Must be called before jump_to_network_app
 */
app_validation_result_t validate_app(
	const uint8_t *img_start,
	const uint8_t *img_end,
	const uint8_t *ram_start,
	const uint8_t *ram_end,
	volatile const image_header_t *image_header,
	const uint8_t core
)
{
	if (core != 4 && core != 7) return (app_validation_result_t){INVALID_CORE_ARG, (uint32_t) core};

	volatile uint32_t *vector_table = (volatile uint32_t *) img_start;
	const uint32_t msp = (uint32_t) vector_table[0];
	const uint32_t reset_handler_addr = (uint32_t) vector_table[1];

	if (
		((image_header->magic >> 24) & 0xFF) != 'y' ||
		((image_header->magic >> 16) & 0xFF) != 'j' ||
		((image_header->magic >> 8) & 0xFF) != 's' ||
		(image_header->magic & 0xFF) != core + '0'
	) return (app_validation_result_t){INVALID_APP_MAGIC, image_header->magic};

	if (image_header->image_size_bytes == 0 || image_header->image_size_bytes > (uint32_t) img_end - (uint32_t) img_start) {
		return (app_validation_result_t){IMG_SIZE_OUT_OF_RANGE, image_header->image_size_bytes};
	}

	uint32_t calculated_crc = crc32(img_start, image_header->image_size_bytes);
	if (image_header->image_crc != calculated_crc) {
		return (app_validation_result_t){CRC_MISMATCH, calculated_crc};
	}

	if (msp <= (uint32_t) ram_start || msp > (uint32_t) ram_end) {
		return (app_validation_result_t){MSP_OUT_OF_RANGE, msp};
	}

	// Procedure Call Standard for the Arm Architecture Page 21: Stack must be double word aligned.
	// It defines an externally visible interface in section 2.3 as an interface between separately compiled or separately assembled routines.
	if ((msp % 8) != 0) {
		return (app_validation_result_t){MSP_NOT_ALIGNED, msp};
	}

	// Least significant bit of a function indicates instruction type. Cortex-M4/M7 only supports Thumb instructions
	if ((reset_handler_addr & 0x1) == 0) {
		return (app_validation_result_t){RESET_HANDLER_NOT_THUMB, reset_handler_addr};
	}

	if (reset_handler_addr < (uint32_t) img_start ||reset_handler_addr >= (uint32_t) img_start + image_header->image_size_bytes) {
		return (app_validation_result_t){RESET_HANDLER_OUT_OF_RANGE, reset_handler_addr};
	}

	return (app_validation_result_t){APP_VALIDATION_OK, 0};
}

/**
 * Releases the M7 so it boots the user application at img_start.
 * Call only after validate_app() has passed for the M7 image.
 *
 * The M7 boots from the address in the BOOT_CM7_ADD0 option byte (used while the
 * BOOT0 pin is low). That option byte stores only the top 16 bits of the address,
 * so img_start must be 64 KB aligned and must match it. Releasing the M7 with any
 * other address would make it fetch its vector table from the wrong place, so
 * every check below runs before the release.
 */
user_app_start_result_t start_user_application(const uint8_t *img_start) {
	const uint32_t boot_addr = (uint32_t) img_start;

	// Option byte BCM7 = 1 means the M7 already started at power-up, so it is not ours to release.
	if ((FLASH->OPTSR_CUR & FLASH_OPTSR_BCM7) != 0U) {
		return (user_app_start_result_t){M7_BOOTS_AT_RESET, FLASH->OPTSR_CUR};
	}

	// BOOT_C1 is cleared only by a system reset; set already means the M7 was released before.
	if ((RCC->GCR & RCC_GCR_BOOT_C1) != 0U) {
		return (user_app_start_result_t){M7_ALREADY_RELEASED, RCC->GCR};
	}

	if ((boot_addr & 0xFFFFU) != 0U) {
		return (user_app_start_result_t){M7_BOOT_ADDR_NOT_ALIGNED, boot_addr};
	}

	const uint32_t option_boot_addr = (FLASH->BOOT7_CUR & FLASH_BOOT7_BCM7_ADD0) << 16;
	if (option_boot_addr != boot_addr) {
		return (user_app_start_result_t){M7_BOOT_ADDR_MISMATCH, option_boot_addr};
	}

	HAL_RCCEx_EnableBootCore(RCC_BOOT_C1);

	return (user_app_start_result_t){USER_APP_START_OK, 0};
}

