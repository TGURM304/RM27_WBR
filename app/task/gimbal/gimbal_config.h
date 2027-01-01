//
// Created by klnormal on 12/29/26.
//

#ifndef TROBOT_GIMBAL_CONFIG_H
#define TROBOT_GIMBAL_CONFIG_H

#include "bsp/can.h"

namespace Gimbal {
    inline constexpr unsigned ctrl_freq = 1000;  // Hz
}

//机械相关参数
#define YAW_ZERO 6000
#define PIT_DIRECTION (-1.0f)

// RM26 的 Pitch 编码器机械行程（rad），RM27 上电前需复核。
#define PIT_LIMIT_MIN (0.75f)
#define PIT_LIMIT_MAX (1.50f)
#define PIT_FEEDBACK_TIMEOUT_MS (10u)

// GM6020 电流模式，转矩常数 0.741 N·m/A，±3 A 对应 CAN 给定 ±16384。
#define YAW_KT (0.741f)
#define YAW_MAX_CURRENT (3.0f)
#define YAW_MAX_CMD (16384.0f)

// 云台电机力矩上限单位为 N·m。
#define TEST_YAW_TORQUE_MAX (2.24f)
#define YAW_TEMP_STOP (75u)
#define YAW_FEEDBACK_TIMEOUT_MS (3u)
#define YAW_INS_TIMEOUT_MS (20u)
#define TEST_PIT_TORQUE_MAX (1.0f)
#define TEST_RC_DEADBAND (20)
#define TEST_RC_TIMEOUT_MS (50u)
#define TEST_DJI_TIMEOUT_MS (10u)

// 右摇杆水平满杆时的目标角速度（rad/s）。
#define YAW_RC_RATE (15.0f)
//硬件设置
#define YAW_CAN_PORT E_CAN_3
#define PIT_CAN_PORT E_CAN_1
#define PIT_MASTER_ID 0x11
#define PIT_SLAVE_ID 0x01

//功能调试参数
// 当前试调值，J 单位 kg·m²。库仑摩擦前馈沿用 RM26，幅值换算为 N·m。
#define YAW_FRICTION_NM (YAW_KT * 0.22f)
#define YAW_FRICTION_SLOPE (1.5f)
#define YAW_VISCOUS (0.002f)  // N·m·s/rad，试调初值，待实测标定。
// 以原始角差判断 0.01° 死区。宽度 1° 时，0.2° 处的倍率为 1 + 5.2 / (1 + 0.2²) = 6。
#define YAW_SMC {.C = 12.0f, .K = 45.0f, .error_eps = 0.05f/180.0f*M_PI, .q = 21.0f, .p = 27.0f, \
                 .u_max = TEST_YAW_TORQUE_MAX, .J = 0.01395f, .angle = 0.0, .ang_vel = 0.0f, .epsilon = 0.1f, \
                 .wrap_angle = true, .error_gain = 5.2f, .error_width = M_PI / 180.0f}
// #define YAW_SMC {.C = 35.0f, .K = 130.0f, .error_eps = 0.001f, .q = 21.0f, .p = 27.0f, \
// .u_max = 16384, .J = 1.0f, .angle = 0.0, .ang_vel = 0.0f, .epsilon = 0.5f, \
// .wrap_angle = true}
#define TRIGGER_SPEED {.kp = 20.0f,  .ki = 0.0f,  .kd = 0.0f, .int_limit = 1000.0f,  .out_limit = 16384.0f}
#define PITCH_POS_PID  {.kp = 15.0f,  .ki = 0.0f,  .kd = 0.0f, .int_limit = 0.0f,  .out_limit = 8.0f}
#define PIT_SPEED_PID {.kp = 2.0f,  .ki = 0.5f,  .kd = 0.0f, .int_limit = TEST_PIT_TORQUE_MAX, .out_limit = TEST_PIT_TORQUE_MAX}

#endif //TROBOT_GIMBAL_CONFIG_H
