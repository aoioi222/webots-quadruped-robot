/**
 ******************************************************************************
 * @file    Jacobian_matrix.h
 * @brief   ��������˵����ſɱȾ����
 *          ʵ�ֹؽڿռ�<->�ѿ����ռ���ٶ�/��/���ٶ�ӳ�䡢����α�桢�ſɱȵ���IK
 ******************************************************************************
 */

#ifndef JACOBIAN_MATRIX_H
#define JACOBIAN_MATRIX_H

#include "Foot_structure.h"
#include "Forward_kinematics_calculate.h"
#include "Inverse_kinematics_calculate.h"

/************************* �ſɱȼ�����غ궨�� *************************/
// ����������������ֵ�ȶ�����ֵ
// 雅可比计算宏定义已集中到 robot_config.h（JACOBIAN_EPSILON、IK_JACOBIAN_ITER_MAX 等）

/************************* ö�����Ͷ��� *************************/

/**
 * @brief �ſɱȾ�������״̬ö��
 */
typedef enum
{
    JACOBIAN_SINGULAR_NONE = 0, // �����죬����
    JACOBIAN_SINGULAR_NEAR,     // �ӽ�����λ��
    JACOBIAN_SINGULAR_FULL      // ��ȫ���죬��������
} JacobianSingularStatus_t;

/**
 * @brief �ſɱȵ���IK������
 */
typedef enum
{
    IK_JACOBIAN_SUCCESS = 0,       // ���ɹ�
    IK_JACOBIAN_ERR_ITER_LIMIT,    // �ﵽ����������δ����
    IK_JACOBIAN_ERR_SINGULAR,      // ����λ�ε������ʧ��
    IK_JACOBIAN_ERR_INVALID_PARAM, // ��������Ƿ�
    IK_JACOBIAN_ERR_FK_FAILED,     // �ڲ����˶�ѧ����ʧ��
    IK_JACOBIAN_ERR_INVALID_MODE   // ��Ч��IK���ģʽ
} IKJacobianError_t;

/**
 * @brief ���˶�ѧ���ģʽ
 */
typedef enum
{
    IK_MODE_GEOMETRY = 0, // �����η�����IK
    IK_MODE_JACOBIAN,     // �ſɱȵ�����IK
    IK_MODE_AUTO          // �Զ�ģʽ�������ſɱȣ�ʧ�ܽ������η�
} IKMode_t;

/************************* �ṹ�嶨�� *************************/

/**
 * @brief 3��3�ſɱȾ���ṹ��
 * @note  ����3���ɶȽṹ������Ϊϡ��ṹ��
 *        J = [
 *          [0    J01  J02],   // vx (ǰ��)
 *          [J10  0    0  ],   // vy (����)
 *          [J20  J21  J22]    // vz (����)
 *        ]
 */
typedef struct
{
    float data[3][3];
} JacobianMat_t;

/**
 * @brief ��ʱ����Ĺ켣��ṹ��
 */
typedef struct
{
    FootPosition_t pos; // ��������ϵ���λ�� m
    float time_s;       // ʱ��� s
} TrajPoint_t;

/************************* ���⺯������ *************************/

/**
 * @name: matrix_pinv_lightweight
 * @brief: 计算稀疏雅可比矩阵的阻尼伪逆
 * @param: J：输入矩阵；J_pinv：三阶输出矩阵
 * @return: 无
 * @note: 使用固定阻尼；近奇异时采用简化结果
 */
void matrix_pinv_lightweight(JacobianMat_t *J, float J_pinv[3][3]);

/**
 * @name: leg_jacobian_calc
 * @brief: 计算单腿当前姿态的雅可比矩阵
 * @param: leg_id：腿编号；joint_angles：关节角度，单位度；J：输出矩阵
 * @return: 无
 * @note: 空输入或输出指针时直接返回
 */
void leg_jacobian_calc(Leg_ID_t leg_id, const LegJointAngles_t *joint_angles, JacobianMat_t *J);

/**
 * @name: jacobian_vel_forward_map
 * @brief: 将关节角速度映射为足端速度
 * @param: J：雅可比矩阵；joint_vel_deg：关节角速度，度/s；foot_vel：输出足端速度，m/s
 * @return: 无
 * @note: 使用矩阵中的稀疏项
 */
void jacobian_vel_forward_map(const JacobianMat_t *J, const float joint_vel_deg[3], FootVelocity_t *foot_vel);

/**
 * @name: jacobian_vel_inverse_map
 * @brief: 将足端速度映射为关节角速度
 * @param: leg_id：腿编号；joint_angles：当前关节角；target_foot_vel：目标足端速度 m/s；joint_vel_deg：输出角速度 度/s
 * @return: 无
 * @note: 使用阻尼伪逆
 */
void jacobian_vel_inverse_map(Leg_ID_t leg_id, const LegJointAngles_t *joint_angles,
                              const FootVelocity_t *target_foot_vel, float joint_vel_deg[3]);

/**
 * @name: jacobian_force_map
 * @brief: 将足端力映射为关节力矩
 * @param: J：雅可比矩阵；foot_force：足端力 N；joint_torque：输出关节力矩 N·m
 * @return: 无
 * @note: 使用雅可比矩阵转置的稀疏项
 */
void jacobian_force_map(const JacobianMat_t *J, const float foot_force[3], float joint_torque[3]);

/**
 * @name: jacobian_acc_forward_simple
 * @brief: 简化映射关节角加速度到足端加速度
 * @param: J：雅可比矩阵；joint_acc_deg：关节角加速度 度/s²；foot_acc：输出足端加速度 m/s²
 * @return: 无
 * @note: 忽略雅可比矩阵时间导数项
 */
void jacobian_acc_forward_simple(const JacobianMat_t *J, const float joint_acc_deg[3], FootAcceleration_t *foot_acc);

/**
 * @name: jacobian_acc_inverse_simple
 * @brief: 简化映射足端加速度到关节角加速度
 * @param: leg_id：腿编号；joint_angles：当前关节角；target_acc：目标足端加速度 m/s²；joint_acc_deg：输出角加速度 度/s²
 * @return: 无
 * @note: 使用阻尼伪逆；调用方须提供有效指针
 */
void jacobian_acc_inverse_simple(Leg_ID_t leg_id, const LegJointAngles_t *joint_angles,
                                 const FootAcceleration_t *target_acc, float joint_acc_deg[3]);

/**
 * @name: jacobian_singularity_check
 * @brief: 判断雅可比矩阵的奇异程度
 * @param: J：雅可比矩阵
 * @return: 奇异状态枚举
 * @note: 空指针返回完全奇异
 */
JacobianSingularStatus_t jacobian_singularity_check(const JacobianMat_t *J);

/**
 * @name: leg_ik_jacobian_solve
 * @brief: 迭代求解单腿逆运动学
 * @param: leg_id：腿编号；target_pos：目标足端位置 m；init_angles：初始关节角；result_angles：结果输出
 * @return: 雅可比逆解状态码
 * @note: 输出指针须有效；可能因奇异、正解失败或迭代上限而失败
 */
IKJacobianError_t leg_ik_jacobian_solve(Leg_ID_t leg_id, const FootPosition_t *target_pos,
                                        const LegJointAngles_t *init_angles, LegJointAngles_t *result_angles);

/**
 * @name: leg_ik_solve
 * @brief: 按指定模式求解单腿逆运动学
 * @param: leg_id：腿编号；target_pos：目标足端位置 m；result_angles：关节角输出；mode：求解模式
 * @return: 求解状态码
 * @note: 自动模式仅在奇异或迭代超限时回退几何法
 */
IKJacobianError_t leg_ik_solve(Leg_ID_t leg_id, const FootPosition_t *target_pos,
                               LegJointAngles_t *result_angles, IKMode_t mode);

#endif // JACOBIAN_MATRIX_H

