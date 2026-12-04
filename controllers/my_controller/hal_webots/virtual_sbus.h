#ifndef WEBOTS_VIRTUAL_SBUS_H
#define WEBOTS_VIRTUAL_SBUS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    WEBOTS_MANUAL,
    WEBOTS_SMOKE,
    WEBOTS_LATERAL_LEFT,
    WEBOTS_LATERAL_RIGHT,
    WEBOTS_JUMP,
    WEBOTS_DRIVE,
    WEBOTS_YAW,
    WEBOTS_FALL
} WebotsScenario;

#define WEBOTS_LATERAL_START_S 1.30
#define WEBOTS_JUMP_START_S 2.10
#define WEBOTS_DRIVE_START_S 2.30
#define WEBOTS_DRIVE_END_S 5.30

typedef struct
{
    int gait_key;
    int motion_key;
    bool wheeled;
} WebotsDriveInput;

/**
 * @name:virtual_sbus_init
 * @brief:选择虚拟遥控场景，手动场景下启用键盘。
 * @param:scenario 选择的仿真场景。
 */
void virtual_sbus_init(WebotsScenario scenario);
/**
 * @name:virtual_sbus_set_drive_input
 * @brief:设置驱动测试场景使用的按键输入。
 * @param:input 步态键、运动键和轮式模式配置。
 */
void virtual_sbus_set_drive_input(WebotsDriveInput input);
/**
 * @name:virtual_sbus_read
 * @brief:声明用于读取虚拟 SBUS 通道的接口。
 * @param:channels 接收 16 个通道值的数组。
 * @return:布尔状态，具体语义未定义。
 * @note:当前代码中未找到该函数的实现。
 */
bool virtual_sbus_read(uint16_t channels[16]);
/**
 * @name:virtual_sbus_take_wheel_trace_request
 * @brief:读取并清除轮式轨迹记录请求。
 * @return:存在待处理请求时为 true，否则为 false。
 */
bool virtual_sbus_take_wheel_trace_request(void);
/**
 * @name:virtual_sbus_height_direction
 * @brief:获取键盘高度调节方向。
 * @return:上调为 1，下调为 -1，无调节为 0。
 */
int virtual_sbus_height_direction(void);
/**
 * @name:webots_height_feedback_ready
 * @brief:检查机器人是否静止且四轮近期均有稳定支撑。
 * @return:满足高度反馈条件时为 true，否则为 false。
 * @note:需要 Supervisor 支持及轮胎接触信息。
 */
bool webots_height_feedback_ready(void);

#endif


