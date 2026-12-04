#ifndef WEBOTS_HAL_MAIN_H
#define WEBOTS_HAL_MAIN_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

/**
 * @name:UpctrlTaskMain
 * @brief:控制任务的入口函数。
 * @param:argument 传递给任务入口的参数，仿真启动时为 NULL。
 * @note:具体任务实现不在此头文件中。
 */
void UpctrlTaskMain(void *argument);

#endif

