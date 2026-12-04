#ifndef JUMP_CONTROLLER_H
#define JUMP_CONTROLLER_H

#include "include_head.h"
#include "Foot_structure.h"

typedef enum {
    JUMP_IDLE = 0,
    JUMP_CROUCH,   // 蓄力下蹲
    JUMP_PUSH_OFF, // 蹬地腾空
    JUMP_AERIAL,   // 空中调整
    JUMP_LANDING,  // 落地缓冲
    JUMP_RECOVER,  // 恢复站立
    JUMP_DONE
} JumpPhase_t;

typedef struct {
    JumpPhase_t phase;
    double phase_start_time;
    uint8_t active;
    uint8_t completed;
    LegJointAngles_t output_joints[4]; // 当前帧输出的目标关节角度
} JumpController_t;

// 全局跳跃控制器
extern JumpController_t g_jump_ctrl;

/**
 * @name: jump_controller_init
 * @brief: 初始化跳跃控制器
 * @param: jc：跳跃控制器
 * @return: 无
 * @note: 输出关节角初始化为站立姿态。
 */
void jump_controller_init(JumpController_t *jc);
/**
 * @name: jump_controller_trigger
 * @brief: 触发跳跃动作
 * @param: jc：跳跃控制器；current_time：当前时间
 * @return: 无
 * @note: 跳跃进行中时忽略重复触发。
 */
void jump_controller_trigger(JumpController_t *jc, double current_time);
/**
 * @name: jump_controller_update
 * @brief: 更新跳跃阶段和目标关节角
 * @param: jc：跳跃控制器；current_time：当前时间
 * @return: 无
 * @note: 每次调用至多切换一个阶段。
 */
void jump_controller_update(JumpController_t *jc, double current_time);
/**
 * @name: jump_controller_is_active
 * @brief: 查询跳跃是否活动
 * @param: jc：跳跃控制器
 * @return: 非零表示跳跃活动
 * @note: 无
 */
uint8_t jump_controller_is_active(const JumpController_t *jc);

#endif

