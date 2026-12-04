#ifndef WEBOTS_CMSIS_OS2_H
#define WEBOTS_CMSIS_OS2_H

#include <stdint.h>

typedef enum { osOK = 0 } osStatus_t;

/**
 * @name:osKernelGetTickFreq
 * @brief:获取仿真内核时钟频率。
 * @return:每秒时钟节拍数。
 */
uint32_t osKernelGetTickFreq(void);
/**
 * @name:osKernelGetTickCount
 * @brief:获取从仿真计时起点经过的节拍数。
 * @return:当前节拍计数，按 32 位无符号数回绕。
 */
uint32_t osKernelGetTickCount(void);
/**
 * @name:osDelayUntil
 * @brief:推进仿真并执行周期更新，直到指定节拍。
 * @param:deadline 目标绝对节拍数。
 * @return:正常到达目标时返回 osOK。
 * @note:仿真结束时退出进程；目标时间差须处于有符号 32 位范围。
 */
osStatus_t osDelayUntil(uint32_t deadline);
/**
 * @name:osDelay
 * @brief:按相对节拍数推进仿真。
 * @param:ticks 延迟的节拍数。
 * @return:正常完成时返回 osOK。
 * @note:仿真结束时退出进程；延迟须处于有符号 32 位范围。
 */
osStatus_t osDelay(uint32_t ticks);
/**
 * @name:osThreadExit
 * @brief:关闭轨迹文件、清理 Webots 并结束进程。
 * @note:此函数不返回。
 */
_Noreturn void osThreadExit(void);

#endif

