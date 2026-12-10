/*
 * bl_iwdg.c
 *
 *  Created on: Nov 28, 2026
 *      Author: georgegb
 */

#include "stm32h7xx_hal.h"

static IWDG_HandleTypeDef hiwdg1;

HAL_StatusTypeDef bl_iwdg1_init(void)
{
    hiwdg1.Instance       = IWDG1;
    hiwdg1.Init.Prescaler = IWDG_PRESCALER_4;
    hiwdg1.Init.Window    = IWDG_WINDOW_DISABLE;
    hiwdg1.Init.Reload    = 0xFFF;
    return HAL_IWDG_Init(&hiwdg1);
}
