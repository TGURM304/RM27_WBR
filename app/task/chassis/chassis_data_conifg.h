//
// Created by KLnormal on 2026/11/3.
//

#ifndef TROBOT_CHASSIS_DATA_CONIFG_H
#define TROBOT_CHASSIS_DATA_CONIFG_H

#include <array>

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
// 轮端外力估计参数，独立于现有 CAR_WEIGHT 控制参数。
#define WHEEL_FORCE_BODY_MASS (21.0f)
#define WHEEL_FORCE_LEG_MASS (1.07f)
#define WHEEL_FORCE_INERTIA (0.000482219f)
#define WHEEL_FORCE_AVERAGE_SAMPLES (10u)
#define WHEEL_FORCE_FEEDBACK_TIMEOUT_MS (10u)
#define STEP_RESISTANCE_THRESHOLD (150.0f) // N，向后的轮端阻力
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
#define LEG_GRAVITY_FULL_ANGLE (30.0f / 180.0f * PI) // 相对机体竖直的摆角绝对值，rad
#define LEG_GRAVITY_ZERO_ANGLE (45.0f / 180.0f * PI)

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
#define LEG_LEN_TD_OMEGA (15.0f) // rad/s
#define LEG_LEN_TD_ZETA (1.15f)
#define LEG_LEN_TD_MAX_SPEED (0.5f) // m/s
#define LEG_LEN_TD_DEBUG_DIV (5u) // 串口输出间隔，tick

// 左右腿共用 PID 参数，积分项和输出限幅的单位与各环输出一致。
#define LEG_LEN_PID   {.kp = 8.0f,   .ki = 0.0f,  .kd = 0.0f, .int_limit = 0.0f,  .out_limit = 0.65f}  // 腿长环，m/s
#define LEG_SPEED_PID {.kp = 200.0f, .ki = 15.0f, .kd = 0.0f, .int_limit = 70.0f, .out_limit = 150.0f} // 腿长速度环，N
#define LEG_RAD_PID   {.kp = 20.0f,  .ki = 0.0f,  .kd = 0.0f, .int_limit = 0.0f,  .out_limit = 5.0f}   // 摆角环，rad/s
#define LEG_OMEGA_PID {.kp = 10.0f,  .ki = 1.5f,  .kd = 0.0f, .int_limit = 15.0f,  .out_limit = 30.0f}  // 摆角速度环，N·m

#define JUMP_READY_LEG_LEN (0.14f) // m
#define JUMP_THRUST_END_LEN (0.30f) // m，双腿均严格超过时结束蹬伸
#define JUMP_STABLE_WINDOW_MS (100u)
#define JUMP_STABLE_LEN_RANGE (0.020f) // m，窗口内每条腿允许的最大极差
#define JUMP_ROTOR_SPEED_KP (0.005f) // A/(rad/s)，转子零速环
#define JUMP_WHEEL_CURRENT_LIMIT (1.0f) // A，单轮
#define JUMP_LANDING_LEG_LEN (0.18f) // m
#define JUMP_THRUST_SMALL_TORQUE (30.0f) // N·m，模型关节方向
#define JUMP_THRUST_BIG_TORQUE (-30.0f) // N·m，模型关节方向
#define STEP_LEG_LEN (0.35f)
#define STEP_RETRACT_LEG_LEN (0.15f)
#define STEP_GETUP_LEN (0.20f)
#define STEP_REAR_ANGLE (180.0f / 180.0f * PI) // 机体坐标系，rad
#define STEP_REAR_ANGLE_TOL (30.0f / 180.0f * PI) // rad

//机器人的保护和状态机相关宏定义
#define BODY_PITCH_SAFE (45.0f/180.0f*PI)
#define BODY_LEG_DEG_SAFE (45.0f/180.0f*PI)
#define STAND_LEG_LEN LEG_LEN_MIN
#define NORMAL_INIT_HEIGHT (0.18f)
#define STAND_LEG_RAD (PI / 2.0f)
#define STAND_LEG_RAD_TOL (15.0f/180.0f*PI)
#define STOP_LEG_LEN (0.15f) // m，仅用于正常运行主动停机
#define STOP_LEG_RAD (120.0f / 180.0f * PI) // 机体系摆角，竖直为 π/2
#define STOP_RETRACT_MS (200u)
#define STOP_SPRING_MS (3000u) // 停机第二阶段阻尼伸腿时间
#define STOP_SPRING_START_LEN (0.16f) // m，阻尼伸腿时单腿开始补偿的长度
#define STOP_SPRING_END_LEN (0.20f) // m，补偿达到设定比例的长度
#define STOP_SPRING_GAIN (0.15f) // 停机第二阶段气弹簧补偿比例上限
#define STOP_MIT_KD (5.0f) // N·m/(rad/s)，四关节零速阻尼，驱动范围 0～5
#define OFF_GROUND_DETECTION_ENABLED 1 // 自动离地检测，使用电机与气弹簧共同产生的支撑力
#define OFF_GROUND_FORCE_THRESHOLD (100.0f) // N，双侧支持力之和严格低于时计数
#define ON_GROUND_FORCE_THRESHOLD (60.0f) // N，双侧严格高于时计数
#define GROUND_CONFIRM_TICKS (15u)
#define OFF_GROUND_NORMAL_DELAY_MS (3000u) // 进入 NORMAL 后延迟启用离地检测

#define LQR_ANGLE_GUARD_DELAY_MS (500u)
#define LQR_POSITION_EXIT (0.5f) // m，未叠加配平偏置的位移误差
#define LQR_POSITION_ENTER (0.4f)
#define LQR_POSITION_LIMIT (0.4f)
#define LQR_TRIM_SPEED (0.1f) // m/s，左右轮均满足
#define LQR_TRIM_DELAY_MS (300u)
#define LQR_TRIM_KI (0.5f / 1000.0f) // 每周期的固定增益，不再乘 dt
#define LQR_TRIM_LIMIT (0.5f) // m
#define LQR_KALMAN_VEL_DELAY_MS (3000u) // E_NORMAL 进入后，允许切换 KF 速度的等待时间
#define NORMAL_HEIGHT_MAX LEG_LEN_MAX
#define NORMAL_HEIGHT_COMP_ANGLE (30.0f/180.0f*PI)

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
inline constexpr bool position_trim_enabled = false;
inline constexpr bool wheel_friction_enabled = true;
// 输出轴 rad/s，要求 tanh(0.5 / a) > 0.9。
inline constexpr float wheel_friction_a = 0.30f;
static_assert(wheel_friction_a > 0.0f && wheel_friction_a < 0.33962327f);

// 2026-12-17 架空实测。以 |ω| 减去首档速度为自变量，按常数项至五次项排列，输出 N·m。
struct wheel_friction_curve {
    float min_speed;
    std::array<float, 6> coeff;
};
inline constexpr float wheel_friction_max_speed = 9.0f;
inline constexpr wheel_friction_curve left_wheel_friction{
    0.65f, {0.04021179046f, -0.005986428451f, 0.00576520437f,
            -0.0016477111f, 0.0002020502599f, -9.015824128e-6f}
};
inline constexpr wheel_friction_curve right_wheel_friction{
    0.45f, {0.04528705526f, -0.0005427840277f, 0.004369829329f,
            -0.001363768541f, 0.0001710202992f, -7.610048412e-6f}
};

struct wheel_force_cog_sample {
    float leg_len, along, offset;
};

// param.m 的 l_1D_vec、lb_y_1D_vec、delta_1D_vec，均为 m；偏置向前为正。
inline constexpr std::array<wheel_force_cog_sample, 9> wheel_force_cog_table{{
    {0.14f, 0.023f, -0.107f},
    {0.16f, 0.037f, -0.106f},
    {0.18f, 0.049f, -0.105f},
    {0.20f, 0.061f, -0.103f},
    {0.22f, 0.072f, -0.101f},
    {0.24f, 0.083f, -0.099f},
    {0.26f, 0.094f, -0.095f},
    {0.29f, 0.109f, -0.090f},
    {0.32f, 0.125f, -0.084f},
}};

// 传感器到机体，绕 Z 轴旋转 180°。
inline constexpr float imu_sensor_to_body[9] = {
    -1.0f,  0.0f, 0.0f,
     0.0f, -1.0f, 0.0f,
     0.0f,  0.0f, 1.0f
};
}

#endif //TROBOT_CHASSIS_DATA_CONIFG_H
