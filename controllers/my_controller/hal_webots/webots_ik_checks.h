#ifndef WEBOTS_IK_CHECKS_H
#define WEBOTS_IK_CHECKS_H

#include <stdbool.h>

/**
 * @name:webots_run_ik_checks
 * @brief:初始化机器人状态并运行运动学及摆动轨迹回归检查，打印各项结果。
 * @return:所有检查通过时为 true，否则为 false。
 * @note:调用会重新初始化全局机器人状态。
 */
bool webots_run_ik_checks(void);

#endif

