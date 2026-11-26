//
// Created by KLnormal on 2026/11/3.
//

#ifndef TROBOT_CHASSIS_DATA_CONIFG_H
#define TROBOT_CHASSIS_DATA_CONIFG_H

//所有内容均使用国际单位制

#define PI 3.14159f
#define PI_F32 3.14159f
//offset应该写当前坐标系下设置电机零点后的摆杆相对建模零点的角度
#define J1_OFFSET ((180.0-66.29)/180.0f*PI)
#define J2_OFFSET ((180.0+27.82)/180.0f*PI)
#define J3_OFFSET ((180.0+27.82)/180.0f*PI)
#define J4_OFFSET ((180.0-66.29)/180.0f*PI)
#define J1_dir (-1)
#define J2_dir (-1)
#define J3_dir (1)
#define J4_dir (1)
#define JOINT_TORQUE_LIMIT (40.0f) // 关节电机最终输出力矩绝对值上限，N·m

#define LEFT_MOTOR_DIR (-1)
#define RIGHT_MOTOR_DIR (1)

//机体的物理数据
#define WHEEL_RADIUS 0.058f
#define WHEEL_REDUCTION (268.0f/17.0f)
#define WHEEL_ORIGINAL_REDUCTION (3591.0f / 187.0f)
#define WHEEL_MASS (0.365f)
// 轮端外力估计：0.32 m 固定构型，独立于现有 CAR_WEIGHT 控制参数。
#define WHEEL_FORCE_BODY_MASS (21.0f)
#define WHEEL_FORCE_LEG_MASS (1.07f)
#define WHEEL_FORCE_COG_ALONG (0.125f)
#define WHEEL_FORCE_COG_OFFSET (-0.084f)
#define WHEEL_FORCE_INERTIA (0.000482219f)
#define WHEEL_FORCE_AVERAGE_SAMPLES (10u)
#define WHEEL_FORCE_FEEDBACK_TIMEOUT_MS (10u)
#define SUPPORT_GRAVITY (9.80665f) // m/s²
#define SUPPORT_ACCEL_AVERAGE_SAMPLES (10u)
//驱动轮半轮距
#define WHEEL_DIS (0.4386f/2.0f)


// 原装减速器输出轴力矩常数，N·m/A。
#define WHEEL_ORIGINAL_TORQUE_CONSTANT 0.3f
#define WHEEL_MAX_CURRENT 20.0f
#define WHEEL_MAX_RAW_CURRENT 16384.0f

#define WHEEL_CHASSIS_HZ (1000)
#define CAR_WEIGHT 20.0f

#define LEG_LEN_AB 0.0945f
#define LEG_LEN_AD LEG_LEN_AB
#define LEG_LEN_BC 0.1125f
#define LEG_LEN_CD LEG_LEN_BC
#define LEG_LEN_DG 0.1155f
#define LEG_LEN_AG (LEG_LEN_AD+LEG_LEN_DG)
#define LEG_LEN_GW 0.250f

//稳定后退的行程
#define LEG_STATIC_OFFSET (0)
#define LEG_LEN_MAX (0.35f)
#define LEG_LEN_MIN (0.155f)

//机器人的保护和状态机相关宏定义
#define BODY_PITCH_SAFE (45.0f/180.0f*PI)
#define BODY_LEG_DEG_SAFE (45.0f/180.0f*PI)
#define STAND_LEG_LEN LEG_LEN_MIN
#define NORMAL_INIT_HEIGHT (0.18f)
#define STAND_LEG_RAD (PI / 2.0f)
#define STAND_LEN_MIN (STAND_LEG_LEN - 0.015f)
#define STAND_LEN_MAX (STAND_LEG_LEN + 0.005f)
#define STAND_LEG_RAD_TOL (15.0f/180.0f*PI)
#define OFF_GROUND_FORCE_THRESHOLD (40.0f) // N，单侧严格低于时计数
#define ON_GROUND_FORCE_THRESHOLD (60.0f) // N，双侧严格高于时计数
#define GROUND_CONFIRM_TICKS (15u)
#define OFF_GROUND_NORMAL_DELAY_MS (3000u) // 进入 NORMAL 后延迟启用离地检测

#define LQR_ANGLE_GUARD_DELAY_MS (500u)
#define LQR_KALMAN_VEL_DELAY_MS (3000u) // E_NORMAL 进入后，允许切换 KF 速度的等待时间
#define NORMAL_HEIGHT_MAX LEG_LEN_MAX
#define NORMAL_HEIGHT_COMP_ANGLE (30.0f/180.0f*PI)
#define LEG_SUPPORT_FADE_START (30.0f/180.0f*PI)
#define LEG_SUPPORT_FADE_END (50.0f/180.0f*PI)

#define SLIP_YAW_ERROR_THRESHOLD (0.5f) // rad/s，严格大于时积累置信度
#define SLIP_NORMAL_DELAY_MS (1000u) // 每次进入 NORMAL 后延迟启用打滑检测
#define SLIP_NORM_RISE_STEP (0.1f) // 每拍上升量
#define SLIP_NORM_HOLD_TICKS (20u) // 连续未超限的保持拍数，1拍=1ms
#define SLIP_NORM_FALL_STEP (0.05f) // 保持结束后每拍下降量

#define SLIP_KF_CONFIDENCE_ENTER (0.8f)
#define SLIP_KF_CONFIDENCE_EXIT (0.2f)
// KF 每拍 Q/R 对角协方差，切换参数时保留滤波历史。
#define CHASSIS_KF_Q_VEL (1.0f)
#define CHASSIS_KF_Q_ACC (10.0f)
#define CHASSIS_KF_R_VEL (0.1f)
#define CHASSIS_KF_R_ACC (0.1f)
#define SLIP_KF_Q_VEL (1.0f / 1000.0f)
#define SLIP_KF_Q_ACC (10.0f / 1000.0f)
#define SLIP_KF_R_VEL (0.1f * 100000.0f)
#define SLIP_KF_R_ACC (1.0f)

namespace chassis_config {
// 传感器到机体，绕 Z 轴旋转 180°。
inline constexpr float imu_sensor_to_body[9] = {
    -1.0f,  0.0f, 0.0f,
     0.0f, -1.0f, 0.0f,
     0.0f,  0.0f, 1.0f
};
}

#endif //TROBOT_CHASSIS_DATA_CONIFG_H
