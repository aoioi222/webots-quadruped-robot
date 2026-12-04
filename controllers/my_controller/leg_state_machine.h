/**
 ******************************************************************************
 * @file    leg_state_machine.h
 * @brief   ����״̬��ͷ�ļ�
 ******************************************************************************
 */

#ifndef LEG_STATE_MACHINE_H
#define LEG_STATE_MACHINE_H

#include "include_head.h"
#include "bezier_foot_tra.h"
#include "robot_state.h"
#include "gait_generator.h"

// STANCE_Z_COMPENSATION 已集中到 robot_config.h
/**
 * @brief ����״̬ö��
 */
typedef enum
{
    LEG_STATE_HOLD = 0, // ���ֲ�������ʼ/��ȫ̬��
    LEG_STATE_STANCE,   // ֧���ࣨ���Ժ��ƣ�
    LEG_STATE_SWING,    // �ڶ��ࣨ�������켣��
    LEG_STATE_WHEEL,    // ��ʽģʽ
    LEG_STATE_FOLD,     // ��ȫ�۵�������ģʽ��
    LEG_STATE_UNFOLD,   // չ������
    LEG_STATE_ERROR     // ���󱣻�
} LegState_t;

/**
 * @brief ����״̬��������
 */
typedef struct
{
    Leg_ID_t leg_id;

    LegState_t current_state;
    LegState_t last_state;

    double state_start_time_s;
    double state_duration_s;

    double phase;        // ��ǰ״̬��һ����λ 0~1
    double swing_phase;  // �ڶ�����λ
    double stance_phase; // ֧������λ

    LegTrajContext_t traj_ctx;

    // �ڶ�����ֹ��
    FootPosition_t swing_start_pos;
    FootPosition_t swing_end_pos; // ��Ϊ��һ����stance_start_pos
    // ֧������ֹ��
    FootPosition_t stance_start_pos;
    FootPosition_t stance_end_pos; // ��Ϊ��һ����swing_start_pos
    // ��ǰĿ��λ�ú͹ؽڽǶ�
    FootPosition_t current_target_pos;
    LegJointAngles_t current_joint_angles;

    int ik_fail_count;
    int is_trajectory_finished;
    TrajStatus_t last_traj_status;
    char last_error_msg[128];
    FootPosition_t stance_world_pos;
    uint8_t first_swing_done;
} LegStateMachine_t;

/**
 * @name leg_state_machine_init
 * @brief 初始化单腿状态机
 * @param sm 状态机指针
 * @param leg_id 腿编号
 * @param config 贝塞尔轨迹配置
 * @return 成功返回 0，参数或轨迹初始化失败返回 -1
 * @note 初始状态为保持状态
 */
int leg_state_machine_init(LegStateMachine_t *sm, Leg_ID_t leg_id, BezierTrajConfig_t config);

/**
 * @name leg_state_switch
 * @brief 切换单腿状态
 * @param sm 状态机指针
 * @param new_state 目标状态
 * @param duration_s 状态持续时间，单位秒
 * @param end_pos 目标足端位置，可为空
 * @param current_time_s 当前时间，单位秒
 * @return 成功返回 0，参数无效或迁移不允许返回 -1
 * @note 执行旧状态退出和新状态进入回调
 */
int leg_state_switch(LegStateMachine_t *sm, LegState_t new_state,
                     double duration_s, const FootPosition_t *end_pos,
                     double current_time_s);

/**
 * @name leg_state_machine_update
 * @brief 周期更新单腿状态机
 * @param sm 状态机指针
 * @param current_time_s 当前时间，单位秒
 * @return 成功返回 0，状态机为空返回 -1
 * @note 调用当前状态运行回调
 */
int leg_state_machine_update(LegStateMachine_t *sm, double current_time_s);

/**
 * @name leg_get_target_angles
 * @brief 获取目标关节角
 * @param sm 状态机指针
 * @param out_angles 输出关节角指针
 * @return 无
 * @note 指针为空时不写入输出
 */
void leg_get_target_angles(const LegStateMachine_t *sm, LegJointAngles_t *out_angles);

/**
 * @name leg_get_target_pos
 * @brief 获取目标足端位置
 * @param sm 状态机指针
 * @param out_pos 输出位置指针
 * @return 无
 * @note 指针为空时不写入输出
 */
void leg_get_target_pos(const LegStateMachine_t *sm, FootPosition_t *out_pos);

/**
 * @name leg_state_get_name
 * @brief 查询状态名称
 * @param state 腿状态枚举值
 * @return 状态名称字符串，未知状态返回问号字符串
 * @note 返回静态字符串
 */
const char *leg_state_get_name(LegState_t state);

/**
 * @name leg_state_machine_print
 * @brief 打印单腿状态诊断信息
 * @param sm 状态机指针
 * @return 无
 * @note 状态机为空时打印提示
 */
void leg_state_machine_print(const LegStateMachine_t *sm);

/**
 * @name leg_state_machine_reset
 * @brief 将单腿状态机切回保持状态
 * @param sm 状态机指针
 * @return 无
 * @note 使用机器人当前时间进行状态切换
 */
void leg_state_machine_reset(LegStateMachine_t *sm);

// ģʽ�ж���������

/* 判断腿是否处于四足模式 */
static inline uint8_t leg_is_quadruped_mode(const LegStateMachine_t *sm)
{
    return (sm->current_state == LEG_STATE_STANCE || sm->current_state == LEG_STATE_SWING);
}

/* 判断腿是否处于轮式状态 */
static inline uint8_t leg_is_wheeled_mode(const LegStateMachine_t *sm)
{
    return (sm->current_state == LEG_STATE_WHEEL);
}

/* 判断腿是否处于折叠状态 */
static inline uint8_t leg_is_flight_mode(const LegStateMachine_t *sm)
{
    return (sm->current_state == LEG_STATE_FOLD);
}

/* 判断腿是否处于运动状态 */
static inline uint8_t leg_is_moving(const LegStateMachine_t *sm)
{
    return (sm->current_state == LEG_STATE_SWING ||
            sm->current_state == LEG_STATE_UNFOLD ||
            sm->current_state == LEG_STATE_FOLD);
}

/* 检查状态迁移是否允许 */
static inline uint8_t leg_state_switch_allowed(LegState_t current, LegState_t target)
{
    if (current == LEG_STATE_ERROR)
        return (target == LEG_STATE_HOLD) ? 1 : 0;
    if (current == LEG_STATE_HOLD)
        return 1;
    if ((current == LEG_STATE_STANCE || current == LEG_STATE_SWING) &&
        (target == LEG_STATE_STANCE || target == LEG_STATE_SWING || target == LEG_STATE_HOLD || target == LEG_STATE_ERROR || target == LEG_STATE_WHEEL))
        return 1;
    if (current == LEG_STATE_WHEEL &&
        (target == LEG_STATE_HOLD || target == LEG_STATE_UNFOLD || target == LEG_STATE_STANCE))
        return 1;
    if (current == LEG_STATE_FOLD &&
        (target == LEG_STATE_HOLD || target == LEG_STATE_UNFOLD))
        return 1;
    if (current == LEG_STATE_UNFOLD &&
        (target == LEG_STATE_STANCE || target == LEG_STATE_HOLD))
        return 1;
    return 0;
}

#endif

