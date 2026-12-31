//
// Created by klnormal on 12/29/26.
//

#ifndef TROBOT_GIMBAL_CONFIG_H
#define TROBOT_GIMBAL_CONFIG_H

#include "../../../components/motor/include/motor/dji.h"
#include "../../../components/motor/include/motor/dm.h"
#include "../../../bsp/include/bsp/can.h"

//机械相关参数
#define YAW_ZERO 6000
#define PIT_DIRECTION (-1.0f)
#define LEFT_FRIC_DIRECTION (1.0f)
#define RIGHT_FRIC_DIRECTION (-1.0f)

// RM26 的 Pitch 编码器机械行程（rad），RM27 上电前需复核。
#define PIT_LIMIT_MIN (0.75f)
#define PIT_LIMIT_MAX (1.50f)
#define PIT_FEEDBACK_TIMEOUT_MS (10u)

// GM6020 电流模式，转矩常数 0.741 N·m/A，±3 A 对应 CAN 给定 ±16384。
#define YAW_KT (0.741f)
#define YAW_MAX_CURRENT (3.0f)
#define YAW_MAX_CMD (16384.0f)

// M3508 原装减速箱输出轴，转矩常数单位 N·m/A，C620 电流单位 A。
#define FRIC_KT (0.3f)
#define FRIC_MAX_CURRENT (20.0f)
#define FRIC_MAX_CMD (16384.0f)

// Yaw 单轴调试时关闭摩擦轮测试，各电机力矩上限单位为 N·m。
#define FRIC_TEST_ENABLED (0)
#define TEST_YAW_TORQUE_MAX (1.0f)
#define TEST_PIT_TORQUE_MAX (1.0f)
#define TEST_FRIC_TORQUE_MAX (0.1f)
#define TEST_RC_DEADBAND (20)
#define TEST_RC_TIMEOUT_MS (100u)
#define TEST_DJI_TIMEOUT_MS (10u)

// 右摇杆水平满杆时的目标角速度（rad/s）。
#define YAW_RC_RATE (1.5f)

//硬件设置
#define DJI3508_CAN_PORT E_CAN_2
#define LEFT_FRIC_ID 0x02
#define RIGHT_FRIC_ID 0x01
#define YAW_CAN_PORT E_CAN_3
#define PIT_CAN_PORT E_CAN_1
#define PIT_MASTER_ID 0x11
#define PIT_SLAVE_ID 0x01

//功能调试参数
// 参考 doublej222/trobot_gimbal 的增益。0.001° ≈ 1.74533e-5 rad，20816 kg·mm² = 0.020816 kg·m²。
#define YAW_SMC {.C = 20.0f, .K = 80.0f, .error_eps = 0.1f/180.0f*M_PI, .q = 21.0f, .p = 27.0f, \
                 .u_max = TEST_YAW_TORQUE_MAX, .J = 0.015816f, .angle = 0.0f, .ang_vel = 0.0f, .epsilon = 0.5f}
#define FRIC_SPEED  {.kp = 10.0f,  .ki = 1.0f,  .kd = 0.0f, .int_limit = 3000.0f,  .out_limit = 16384.0f}
#define TRIGGER_SPEED {.kp = 20.0f,  .ki = 0.0f,  .kd = 0.0f, .int_limit = 1000.0f,  .out_limit = 16384.0f}
#define PITCH_POS_PID  {.kp = 15.0f,  .ki = 0.0f,  .kd = 0.0f, .int_limit = 0.0f,  .out_limit = 8.0f}
#define PIT_SPEED_PID {.kp = 2.0f,  .ki = 0.5f,  .kd = 0.0f, .int_limit = TEST_PIT_TORQUE_MAX, .out_limit = TEST_PIT_TORQUE_MAX}

#endif //TROBOT_GIMBAL_CONFIG_H
