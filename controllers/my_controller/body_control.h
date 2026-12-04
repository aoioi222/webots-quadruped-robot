#ifndef BODY_CONTROL_H
#define BODY_CONTROL_H

#include "include_head.h"
#include "leg_state_machine.h"
#include "robot_state.h"

// 姿态PID控制器参数
typedef struct
{
    float kp_pitch;            // 俯仰角比例系数
    float kd_pitch;            // 俯仰角微分系数
    float kp_roll;             // 横滚角比例系数
    float kd_roll;             // 横滚角微分系数
    float max_correction;      // 姿态修正最大Z轴偏移量(m)
    float kp_yaw;              // 偏航角比例系数(m/rad)
    float ki_yaw;              // 偏航角积分系数(m/(rad·s))，抗静态误差
    float kd_yaw;              // 偏航角微分系数(m·s/rad)
    float max_yaw_step;        // 偏航角单次最大修正步长(m)
    float max_yaw_integral;    // 偏航角积分限幅，防止积分饱和
    float dead_zone_pitch_rad; // 俯仰角死区(rad)，小于该值不修正
    float dead_zone_roll_rad;  // 横滚角死区(rad)
    float dead_zone_yaw_rad;   // 偏航角死区(rad)
} AttitudePDConfig_t;

typedef struct
{
    float x;                // ZMP点x轴坐标(m)
    float y;                // ZMP点y轴坐标(m)
    bool is_stable;         // 是否稳定
    float stability_margin; // 稳定裕度(m)，裕度越大越稳定
} ZMPData_t;

// 初始化姿态控制参数
/**
 * @name body_attitude_control_init
 * @brief 初始化机身姿态控制
 * @param 无
 * @return 无
 * @note 设置控制参数并清除目标及误差缓存
 */
void body_attitude_control_init(void);

// 姿态控制更新，每帧调用
/**
 * @name body_attitude_control_update
 * @brief 更新姿态修正量
 * @param leg_sm 四腿状态机指针数组
 * @return 无
 * @note 仅在四足模式下计算，数组参数保留供接口兼容
 */
void body_attitude_control_update(LegStateMachine_t *leg_sm[4]);

// 将姿态修正量应用到支撑腿，在foot_lerp之后、IK之前调用
/**
 * @name body_apply_to_stance_leg
 * @brief 对支撑腿应用姿态高度修正
 * @param sm 腿状态机指针
 * @return 无
 * @note 在足端插值后、逆运动学求解前调用
 */
void body_apply_to_stance_leg(LegStateMachine_t *sm);

// 获取当前姿态修正量
/**
 * @name body_get_correction
 * @brief 获取俯仰和横滚修正量
 * @param pitch_correction 俯仰修正量输出指针
 * @param roll_correction 横滚修正量输出指针
 * @return 无
 * @note 输出指针可为空
 */
void body_get_correction(float *pitch_correction, float *roll_correction);

// 获取当前偏航修正量
/**
 * @name body_get_yaw_correction
 * @brief 获取偏航修正量
 * @param 无
 * @return 当前偏航修正量
 * @note 修正量由姿态控制周期更新
 */
float body_get_yaw_correction(void);

// 重置俯仰目标偏移量
/**
 * @name body_reset_pitch_target
 * @brief 清除手动俯仰目标
 * @param 无
 * @return 无
 * @note 将俯仰目标偏移置零
 */
void body_reset_pitch_target(void);

// 偏航目标初始化标志（外部可重置，用于站立等场景）
extern uint8_t g_yaw_target_initialized;
extern float g_yaw_manual_offset;
extern float g_pitch_target; // 手动俯仰目标偏移量 (rad)

// 计算ZMP
/**
 * @name zmp_calculate
 * @brief 计算支撑中心和稳定裕度
 * @param zmp_out 输出数据指针
 * @param leg_sm 四腿状态机指针数组
 * @return 无
 * @note 无足力传感器时按支撑腿均分受力
 */
void zmp_calculate(ZMPData_t *zmp_out, LegStateMachine_t *leg_sm[4]);

#endif

