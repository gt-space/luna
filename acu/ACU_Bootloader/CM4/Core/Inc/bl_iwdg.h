/*
 * bl_iwdg.h
 *
 *  Created on: Nov 28, 2026
 *      Author: georgegb
 */

#ifndef INC_BL_IWDG_H_
#define INC_BL_IWDG_H_

/* Starts the M7's watchdog from the M4. Call only right before releasing the M7.
 * Once started it can't be stopped besides a system reset. */
HAL_StatusTypeDef bl_iwdg1_init(void);

#endif /* INC_BL_IWDG_H_ */
